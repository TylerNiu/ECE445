#pragma once

#include <Preferences.h>
#include "servo_bus.h"

namespace lamp {

inline int decodeOffset(uint16_t raw) {
    const int magnitude=(raw&0x7ff)|((raw&0x1000)>>1);
    return raw&0x800 ? -magnitude : magnitude;
}

inline uint16_t encodeOffset(int offset) {
    const int magnitude=abs(offset);
    return (magnitude&0x7ff)|((magnitude&0x800)<<1)|(offset<0 ? 0x800 : 0);
}

inline uint16_t recenteredOffset(uint16_t old,int measured,int desired) {
    if (measured==desired) return old;
    const int adjusted=decodeOffset(old)+measured-desired;
    return encodeOffset(((adjusted+2048+counts)%counts)-2048);
}

struct ServoCalibration {
    uint8_t limits[4]{};
    uint8_t offset[2]{};
    uint8_t lock=0;
};

struct HomeJournal {
    uint8_t changed=0;
    ServoCalibration prior[4]{};
};

class HomeRealignment {
public:
    bool begin() { return ready=storage.begin("lamp-home",false); }
    bool blocked() { return !ready || storage.isKey("pending"); }

    const char *apply(ServoBus &bus,const Raw &measured,HardwareSerial &report) {
        if (blocked()) return "RECOVERY_REQUIRED";
        HomeJournal journal;
        ServoCalibration wanted[4];
        for (int i=0;i<4;++i) {
            Feedback live{};
            auto &prior=journal.prior[i];
            auto &next=wanted[i];
            const uint8_t id=i+1;
            if (!bus.feedback(id,live) || abs(live.raw-measured[i])>2 ||
                !readCalibration(bus,id,prior)) return "UNSTABLE_OR_UNREADABLE";
            next=prior;
            setWord(next.limits,minimum[i]);
            setWord(next.limits+2,maximum[i]);
            setWord(next.offset,recenteredOffset(word(prior.offset),live.raw,nominalHome[i]));
            next.lock=1;
            if (memcmp(prior.offset,next.offset,2)==0 &&
                memcmp(prior.limits,next.limits,4)==0 && prior.lock==next.lock) continue;
            if (live.torque) {
                report.printf("LAMP2 HOME_DETAIL ID%d TORQUE_ON\n",id);
                return "JOINT_NEEDS_FREE";
            }
            journal.changed|=1u<<i;
        }
        if (!journal.changed) return nullptr;
        if (storage.putBytes("pending",&journal,sizeof(journal))!=sizeof(journal))
            return "JOURNAL_WRITE_FAILED";
        for (int i=0;i<4;++i) {
            if (!(journal.changed&(1u<<i))) continue;
            Feedback live{};
            const uint8_t id=i+1;
            const char *failure=nullptr;
            if (!bus.feedback(id,live) || abs(live.raw-measured[i])>2)
                failure="POSITION_CHANGED_BEFORE_WRITE";
            else
                failure=program(bus,id,wanted[i]);
            if (!failure && (!bus.feedback(id,live) || abs(live.raw-nominalHome[i])>2))
                failure="POSITION_READBACK";
            if (failure) {
                report.printf("LAMP2 HOME_DETAIL ID%d %s actual=%d expected=%d\n",
                              id,failure,live.raw,nominalHome[i]);
                return rollback(bus,journal) ? "WRITE_OR_POSITION_CHECK_FAILED" : "RECOVERY_REQUIRED";
            }
        }
        return storage.remove("pending") ? nullptr : "RECOVERY_REQUIRED";
    }

    bool recover(ServoBus &bus) {
        HomeJournal journal;
        if (!ready || storage.getBytesLength("pending")!=sizeof(journal) ||
            storage.getBytes("pending",&journal,sizeof(journal))!=sizeof(journal) ||
            journal.changed==0 || journal.changed>15) return false;
        for (int i=0;i<4;++i)
            if ((journal.changed&(1u<<i)) && !valid(journal.prior[i])) return false;
        return rollback(bus,journal);
    }

private:
    Preferences storage;
    bool ready=false;

    static void setWord(uint8_t *data,uint16_t value) {
        data[0]=value&0xff;
        data[1]=value>>8;
    }

    static bool valid(const ServoCalibration &entry) {
        return entry.lock<=1 && word(entry.offset)<=8191 &&
               word(entry.limits)<=word(entry.limits+2) && word(entry.limits+2)<counts;
    }

    static bool readCalibration(ServoBus &bus,uint8_t id,ServoCalibration &entry) {
        return bus.read(id,9,4,entry.limits) && bus.read(id,31,2,entry.offset) &&
               bus.read(id,55,1,&entry.lock) && valid(entry);
    }

    static const char *program(ServoBus &bus,uint8_t id,const ServoCalibration &entry) {
        uint8_t torque, mode, unlock=0;
        if (!bus.read(id,40,1,&torque) || torque ||
            !bus.read(id,33,1,&mode) || mode) return "TORQUE_OR_MODE_CHECK";
        const char *failure=nullptr;
        if (!bus.writeCalibrationRegister(id,55,&unlock,1)) failure="UNLOCK_READBACK";
        else if (!bus.writeCalibrationRegister(id,31,entry.offset,2)) failure="OFFSET_READBACK";
        else if (!bus.writeCalibrationRegister(id,9,entry.limits,4)) failure="LIMITS_READBACK";
        if (!bus.writeCalibrationRegister(id,55,&entry.lock,1)) return "LOCK_READBACK";
        return failure;
    }

    bool rollback(ServoBus &bus,const HomeJournal &journal) {
        bool restored=true;
        for (int i=3;i>=0;--i) {
            if (!(journal.changed&(1u<<i))) continue;
            ServoCalibration actual;
            const auto &prior=journal.prior[i];
            if (readCalibration(bus,i+1,actual) &&
                memcmp(actual.limits,prior.limits,4)==0 &&
                memcmp(actual.offset,prior.offset,2)==0 && actual.lock==prior.lock) continue;
            if (program(bus,i+1,prior)) restored=false;
        }
        return restored && storage.remove("pending");
    }
};

}  // namespace lamp
