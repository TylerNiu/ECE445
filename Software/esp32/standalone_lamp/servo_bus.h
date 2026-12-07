#pragma once

#include <Arduino.h>
#include <cstring>
#include "arm_config.h"

namespace lamp {
// These are the existing STS interface's logic-side pins.
constexpr int servoRx=39, servoTx=40, servoTxEnable=38;
// The supplied esp32_motor1_test.ino drives the custom-board enable high.
constexpr int servoTransmitLevel=HIGH, servoReceiveLevel=LOW;

inline uint16_t word(const uint8_t *bytes) { return bytes[0] | (static_cast<uint16_t>(bytes[1])<<8); }

struct Feedback {
    int raw, load, voltage, temperature, goal;
    bool torque;
};

enum class FeedbackStatus { Unknown, Ok, NoReply, InvalidReply, ServoError, InvalidState };

inline const char *feedbackStatusName(FeedbackStatus status) {
    switch (status) {
        case FeedbackStatus::Ok: return "ok";
        case FeedbackStatus::NoReply: return "no-reply";
        case FeedbackStatus::InvalidReply: return "invalid-reply";
        case FeedbackStatus::ServoError: return "servo-error";
        case FeedbackStatus::InvalidState: return "invalid-state";
        default: return "unknown";
    }
}

class ServoBus {
  public:
    void begin() {
        pinMode(servoTxEnable,OUTPUT);
        digitalWrite(servoTxEnable,servoReceiveLevel);
        Serial1.begin(1000000,SERIAL_8N1,servoRx,servoTx);
    }

    FeedbackStatus probe(uint8_t id, int &raw) {
        raw = -1;
        if (!transact(id,1,nullptr,0,nullptr,0,20000u)) return replyStatus;
        const uint8_t request[]{56,2};
        uint8_t position[2];
        if (!transact(id,2,request,sizeof(request),position,sizeof(position),20000u)) {
            return replyStatus;
        }
        if (word(position)>=counts) return FeedbackStatus::InvalidState;
        raw=word(position);
        return FeedbackStatus::Ok;
    }

    bool read(uint8_t id,uint8_t address,uint8_t count,uint8_t *out) {
        uint8_t params[]{address,count};
        return transact(id,2,params,sizeof(params),out,count);
    }

    bool writeCalibrationRegister(uint8_t id,uint8_t address,const uint8_t *data,uint8_t size) {
        if (!((address==9 && size==4) || (address==31 && size==2) ||
              (address==55 && size==1))) return false;
        uint8_t params[5]{address}, verify[4]{};
        memcpy(params+1,data,size);
        // Some status-return configurations omit the write ACK. Allow the
        // servo to finish its EEPROM cycle, then verify without rewriting.
        transact(id,3,params,size+1,nullptr,0);
        for (int attempt=0;attempt<6;++attempt) {
            delay(12);
            if (read(id,address,size,verify) && memcmp(data,verify,size)==0) return true;
        }
        return false;
    }

    bool feedback(uint8_t id,Feedback &out) {
        uint8_t state[11], position[8];
        if (!read(id,33,sizeof(state),state) || !read(id,56,sizeof(position),position)) {
            feedbackStatus[id-1] = replyStatus;
            return false;
        }
        out={word(position),word(position+4)&0x3ff,position[6],position[7],word(state+9),state[7]!=0};
        const bool valid = state[0]==0 && state[7]<=1 && out.raw<counts && out.goal<counts;
        feedbackStatus[id-1] = valid ? FeedbackStatus::Ok : FeedbackStatus::InvalidState;
        return valid;
    }

    FeedbackStatus status(uint8_t id) const { return feedbackStatus[id-1]; }

    bool permitsLimits(uint8_t id) {
        uint8_t limits[4];
        return read(id,9,sizeof(limits),limits) && word(limits)<=minimum[id-1] && word(limits+2)>=maximum[id-1];
    }

    bool goal(uint8_t id,int raw,int speed=speedRaw) {
        uint8_t params[]{41,acceleration,static_cast<uint8_t>(raw),static_cast<uint8_t>(raw>>8),
                         0,0,static_cast<uint8_t>(speed),static_cast<uint8_t>(speed>>8)};
        uint8_t verify[2];
        return transact(id,3,params,sizeof(params),nullptr,0) &&
            read(id,42,sizeof(verify),verify) && word(verify)==raw;
    }

    bool enableTorque(uint8_t id) {
        uint8_t params[]{40,1};
        uint8_t value;
        return transact(id,3,params,sizeof(params),nullptr,0) && read(id,40,1,&value) && value==1;
    }

  private:
    FeedbackStatus replyStatus = FeedbackStatus::Unknown;
    FeedbackStatus feedbackStatus[4]{};

    bool transact(uint8_t id,uint8_t instruction,const uint8_t *params,uint8_t size,
                  uint8_t *out,uint8_t expected,uint32_t timeoutUs=3500u) {
        uint8_t packet[24]{0xff,0xff,id,static_cast<uint8_t>(size+2),instruction};
        if (size) memcpy(packet+5,params,size);
        uint8_t checksum=0;
        for (int i=2;i<5+size;++i) checksum+=packet[i];
        packet[size+5]=~checksum;
        while (Serial1.available()) Serial1.read();
        digitalWrite(servoTxEnable,servoTransmitLevel);
        delayMicroseconds(2);
        Serial1.write(packet,size+6);
        Serial1.flush();
        digitalWrite(servoTxEnable,servoReceiveLevel);

        uint8_t response[24];
        int filled=0;
        const uint32_t start=micros();
        replyStatus = FeedbackStatus::NoReply;
        while (micros()-start<timeoutUs) {
            int value=Serial1.read();
            if (value<0) continue;
            replyStatus = FeedbackStatus::InvalidReply;
            if (filled<2 && value!=0xff) { filled=0; continue; }
            response[filled++]=static_cast<uint8_t>(value);
            if (filled==4 && (response[3]<2 || response[3]>sizeof(response)-4)) {
                filled=0;
                continue;
            }
            if (filled<4 || filled<response[3]+4) continue;
            uint8_t sum=0;
            for (int i=2;i<filled;++i) sum+=response[i];
            if (response[2]==id && sum==0xff && response[3]==expected+2) {
                if (response[4]!=0) {
                    replyStatus = FeedbackStatus::ServoError;
                    return false;
                }
                if (expected) memcpy(out,response+5,expected);
                replyStatus = FeedbackStatus::Ok;
                return true;
            }
            filled=0;
        }
        return false;
    }
};
}  // namespace lamp
