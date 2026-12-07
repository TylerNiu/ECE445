#include <Arduino.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "arm_kinematics.h"
#include "servo_bus.h"
#include "home_realign.h"

using namespace lamp;

namespace {
constexpr int lightPin=4;
// Schematic net names are from the Pi's perspective. GPIO18 is VBUS_SENSE.
constexpr int piRx=16, piTx=17;
HardwareSerial &host=Serial2;
constexpr uint32_t linkTimeout=500;
constexpr uint32_t feedbackPeriod=50;
constexpr uint32_t planBudgetUs=35000;
constexpr uint32_t exactAimBudgetUs=24000;
constexpr int armGoalTolerance=8;  // Encoder counts of allowed position error at rest.

enum class Gesture : unsigned { None, Point, Victory, OpenPalm, ClosedFist };
struct Frame {
    uint32_t number;
    Gesture gesture;
    Vec ray;
    Raw cameraRaw;
    bool hasTrackingRay;
};

ServoBus bus;
HomeRealignment homeRealignment;
Feedback feedback[4]{};
Raw measured=home, commanded=home, savedDesk=home;
Raw homeAnchor{};
uint32_t homeStillSince=0;
bool homeAnchorValid=false;
bool known[4]{}, haveFeedback=false, haveDesk=false;
bool connected=false, armed=false, fault=false, pwmReady=false;
bool pendingFrame=false, haveSequence=false;
bool previewFollow=false;
bool awaitingInitialView=false;
Frame frame{};
Mode mode=Mode::Desk, destination=Mode::Sphere;
Mode targetSurface=Mode::Desk;
bool transitioning=false;
uint32_t transitionStart=0, transitionTimeout=0;
uint32_t lastFeedback=0, lastFrame=0, previousFrame=0, sequence=0, planStart=0;
uint32_t hotSince[4]{}, loadedSince[4]{};
bool hot[4]{}, loaded[4]{};
float brightness=0;
Gesture previousGesture=Gesture::None;
uint32_t gestureStart=0, gestureFrames=0;
bool victoryLatched=false;
Vec filtered{}, lastTarget{};
Vec lastReachable[2]{};
bool haveReachable[2]{};
bool approximateGoal=false;
uint32_t lastGoalAt=0, manualModeAt=0;
bool manualModeHold=false;
uint32_t firstTarget=0, lastObservation=0;
int targetFrames=0;
bool haveGoalTarget=false;
const char *lastFollowReport=nullptr;
uint32_t lastFollowReportAt=0;
char input[160];
unsigned filled=0;
bool overflow=false;

bool expired() { return micros()-planStart>planBudgetUs; }
bool exactAimExpired() { return micros()-planStart>exactAimBudgetUs; }
const char *modeName() { return mode==Mode::Desk ? "DESK" : "SPHERE"; }

void setLight(float value) {
    brightness=clamp(value,0,255);
    if (pwmReady) ledcWrite(lightPin,static_cast<uint32_t>(std::lround(brightness)));
}

void clearTarget() {
    targetFrames=0;
    haveGoalTarget=false;
}

void reportFollow(const char *reason,uint32_t duration=0) {
    const uint32_t now=millis();
    if (lastFollowReport && !strcmp(lastFollowReport,reason) && now-lastFollowReportAt<1000) return;
    lastFollowReport=reason;
    lastFollowReportAt=now;
    host.printf("LAMP2 FOLLOW %s %lu\n",reason,static_cast<unsigned long>(duration));
}

void stopMotion(int skip=-1,const char *reason=nullptr) {
    const bool wasArmed=armed;
    armed=false;
    transitioning=false;
    clearTarget();
    bool held=true;
    for (int i=0;wasArmed && i<4;++i) {
        Feedback current{};
        if (i==skip || !bus.feedback(i+1,current) || current.voltage<100 || current.voltage>130 ||
            current.raw<minimum[i] || current.raw>maximum[i]) {
            held=false;
            continue;
        }
        if (current.torque && !bus.goal(i+1,current.raw,10)) held=false;
    }
    if (reason) host.printf("LAMP2 FAULT %s %d\n",reason,skip+1);
    if (wasArmed) host.println(held ? "LAMP2 HOLD" : "LAMP2 HOLD_UNCONFIRMED");
}

void latchFault(const char *reason,int skip=-1) {
    if (fault) return;
    fault=true;
    stopMotion(skip,reason);
}

void measureServos(uint32_t now) {
    const uint32_t dt=now-lastFeedback;
    const Raw last=measured;
    const bool hadFeedback=haveFeedback;
    haveFeedback=true;
    for (int i=0;i<4;++i) {
        known[i]=bus.feedback(i+1,feedback[i]);
        if (!known[i]) {
            haveFeedback=false;
            hot[i]=loaded[i]=false;
            if (armed) latchFault("SERVO_FEEDBACK",i);
            continue;
        }
        const Feedback &f=feedback[i];
        measured[i]=f.raw;
        if (f.temperature>=55 && !hot[i]) hotSince[i]=now;
        if (f.load>=600 && !loaded[i]) loadedSince[i]=now;
        hot[i]=f.temperature>=55;
        loaded[i]=f.load>=600;
        if (armed && (f.voltage<100 || f.voltage>130 ||
                      (hot[i] && now-hotSince[i]>=5000) ||
                      (loaded[i] && now-loadedSince[i]>=1500))) latchFault("SERVO_HEALTH",i);
        if (armed && ((hadFeedback && std::abs(f.raw-last[i])>speedRaw*dt/1000.f+12.f) ||
                      (f.torque && f.goal!=commanded[i]))) {
            char detail[96];
            snprintf(detail,sizeof(detail),"UNEXPECTED_MOTION ID%d previous=%d raw=%d goal=%d expected=%d",
                     i+1,last[i],f.raw,f.goal,commanded[i]);
            latchFault(detail);
        }
    }
    if (armed && (!haveFeedback || !safeTransition(last,measured,commanded))) latchFault("WORKSPACE");
    if (!armed) {
        bool nearAnchor=haveFeedback && homeAnchorValid;
        for (int i=0;i<4;++i) {
            if (std::abs(measured[i]-homeAnchor[i])>8) nearAnchor=false;
        }
        if (!nearAnchor) {
            homeAnchor=measured;
            homeStillSince=now;
            homeAnchorValid=haveFeedback;
        }
    }
    lastFeedback=now;
    if (connected && haveFeedback) {
        host.printf("LAMP2 POSE %d %d %d %d %s %d\n",
                      measured[0],measured[1],measured[2],measured[3],modeName(),armed);
    }
}

void captureHome(bool realign=false) {
    if (armed || fault) {
        host.println("LAMP2 HOME_REFUSED DISARM_OR_CHECK_FAULT");
        return;
    }
    const uint32_t now=millis();
    if (!haveFeedback || !homeAnchorValid || now-lastFeedback>100 || now-homeStillSince<250) {
        host.println("LAMP2 HOME_WAIT STEADY_ENCODERS");
        return;
    }
    if (homeRealignment.blocked()) {
        host.println("LAMP2 HOME_REFUSED RECOVERY_REQUIRED");
        return;
    }
    if (realign) {
        const char *error=homeRealignment.apply(bus,measured,host);
        if (error) {
            host.printf("LAMP2 HOME_REFUSED %s\n",error);
            return;
        }
        home=nominalHome;
        measured=home;
        homeAnchorValid=false;
        haveFeedback=false;
    } else {
        if (!safeTransition(measured,measured,measured)) {
            host.println("LAMP2 HOME_REFUSED WORKSPACE");
            return;
        }
        home=measured;
    }
    haveReachable[0]=haveReachable[1]=false;
    haveDesk=false;
    mode=Mode::Desk;
    awaitingInitialView=true;
    clearTarget();
    host.printf("LAMP2 HOME_SET %d %d %d %d\n",home[0],home[1],home[2],home[3]);
}

void armMotion() {
    if (armed) { host.println("LAMP2 ARMED"); return; }
    if (homeRealignment.blocked()) {
        host.println("LAMP2 ARM_REFUSED HOME_RECOVERY_REQUIRED");
        return;
    }
    if (!connected || fault || !haveSequence || millis()-lastFrame>linkTimeout) {
        host.println("LAMP2 ARM_REFUSED LINK_OR_FEEDBACK");
        return;
    }
    measureServos(millis());
    if (!haveFeedback || millis()-lastFrame>linkTimeout) {
        host.println("LAMP2 ARM_REFUSED LINK_OR_FEEDBACK");
        return;
    }
    for (int i=0;i<4;++i) {
        if (hot[i] || loaded[i] || feedback[i].voltage<100 || feedback[i].voltage>130 ||
            !bus.permitsLimits(i+1)) {
            host.printf("LAMP2 ARM_REFUSED SERVO_%d_LIMITS_OR_HEALTH\n",i+1);
            return;
        }
        if (feedback[i].torque && std::abs(feedback[i].goal-measured[i])>armGoalTolerance) {
            host.printf("LAMP2 ARM_REFUSED ID%d_ACTIVE_GOAL raw=%d goal=%d\n",
                        i+1,measured[i],feedback[i].goal);
            return;
        }
        commanded[i]=feedback[i].torque ? feedback[i].goal : measured[i];
    }
    if (!safeTransition(measured,commanded,commanded)) {
        host.println("LAMP2 ARM_REFUSED WORKSPACE");
        return;
    }
    armed=true;
    host.println("LAMP2 ARMED");
}

bool sendGoal(const Raw &goal) {
    if (!safeTransition(measured,commanded,goal)) return false;
    for (int i=0;i<4;++i) {
        if (std::abs(goal[i]-commanded[i])<=2 && feedback[i].torque) continue;
        if (!bus.goal(i+1,goal[i]) || (!feedback[i].torque && !bus.enableTorque(i+1))) {
            latchFault("GOAL_ACK",i);
            return false;
        }
        commanded[i]=goal[i];
        feedback[i].torque=true;
    }
    return true;
}

void switchMode(uint32_t now) {
    destination=mode==Mode::Desk ? Mode::Sphere : Mode::Desk;
    Raw goal;
    if (mode==Mode::Desk && deskVisible(measured)) {
        savedDesk=measured;
        haveDesk=true;
    }
    planStart=micros();
    if (!planView(destination,measured,commanded,haveDesk ? &savedDesk : nullptr,goal,expired) ||
        !sendGoal(goal)) {
        host.println("LAMP2 MODE_REFUSED NO_SAFE_VIEW");
        return;
    }
    int travel=0;
    for (int i=0;i<4;++i) travel=std::max(travel,std::abs(commanded[i]-measured[i]));
    transitioning=true;
    transitionStart=now;
    transitionTimeout=2000+2000u*travel/speedRaw;
    clearTarget();
    host.println(destination==Mode::Desk ? "LAMP2 LOWERING" : "LAMP2 RAISING");
}

void finishViewTransition(uint32_t now) {
    mode=destination;
    transitioning=false;
    awaitingInitialView=false;
    manualModeAt=now;
    manualModeHold=true;
    clearTarget();
    host.printf("LAMP2 MODE %s\n",modeName());
}

void processFrame(const Frame &incoming,uint32_t now) {
    auto gesture=incoming.gesture;
    const uint32_t dt=std::min<uint32_t>(150,now-previousFrame);
    if (gesture!=previousGesture || now-previousFrame>250) {
        previousGesture=gesture;
        gestureStart=now;
        gestureFrames=0;
    }
    previousFrame=now;
    ++gestureFrames;
    const bool confirmed=gestureFrames>=3 && now-gestureStart>=300;
    if (gesture==Gesture::Point && gestureFrames>=2) victoryLatched=false;
    if (!previewFollow && confirmed && (gesture==Gesture::OpenPalm || gesture==Gesture::ClosedFist)) {
        const float direction=gesture==Gesture::OpenPalm ? 1.f : -1.f;
        setLight(brightness+direction*80.f*dt/1000.f);
    }
    if ((!armed && !previewFollow) || transitioning) return;
    if (gesture==Gesture::Victory) {
        clearTarget();
        if (armed && confirmed && !victoryLatched) {
            victoryLatched=true;
            switchMode(now);
        }
        return;
    }
    if (!incoming.hasTrackingRay) {
        targetFrames=0;
        reportFollow("WAITING_FOR_POINT");
        return;  // Keep the previous certified goal.
    }
    Vec point;
    for (int i=0;i<4;++i)
        if (std::abs(incoming.cameraRaw[i]-measured[i])>120) {
            targetFrames=0;
            reportFollow("POSE_MISMATCH");
            return;
        }
    Mode surface=mode;
    if (manualModeHold && now-manualModeAt>=2000) manualModeHold=false;
    const bool hit=previewFollow || manualModeHold
        ? project(mode,incoming.cameraRaw,incoming.ray,point)
        : selectSurface(mode,incoming.cameraRaw,incoming.ray,surface,point);
    if (!hit) {
        targetFrames=0;
        reportFollow("RAY_MISSES_SURFACE");
        return;
    }
    // HOME points up, so an early tracking ray can otherwise enter Sphere
    // before the first V sign has started the checked forward raise.
    if (armed && !previewFollow && awaitingInitialView && surface==Mode::Sphere) {
        targetFrames=0;
        reportFollow("WAITING_FOR_INITIAL_V");
        return;
    }
    if (surface!=targetSurface) {
        targetSurface=surface;
        clearTarget();
    }
    if (!targetFrames || now-lastObservation>350 || norm(point-filtered)>80) {
        filtered=point;
        firstTarget=now;
        targetFrames=0;
    } else {
        filtered=smoothTarget(filtered,point,now-lastObservation);
        if (surface==Mode::Sphere) {
            Vec center{0,0,tableZ}, relative=filtered-center;
            filtered=center+relative*(sphereRadius/norm(relative));
        }
    }
    lastObservation=now;
    ++targetFrames;
    if (targetFrames<3 || now-firstTarget<150) {
        if (previewFollow) reportFollow("CONFIRMING_POINT");
        return;
    }
    if (haveGoalTarget && norm(filtered-lastTarget)<3 &&
        (!approximateGoal || now-lastGoalAt<350)) return;
    Raw goal;
    planStart=micros();
    const Raw &previous=previewFollow ? measured : commanded;
    const int surfaceIndex=surface==Mode::Desk ? 0 : 1;
    Vec accepted=filtered;
    const bool exact=planAim(surface,measured,previous,filtered,goal,exactAimExpired);
    const bool solved=exact || planNearbyAim(surface,measured,previous,filtered,
        haveReachable[surfaceIndex] ? &lastReachable[surfaceIndex] : nullptr,goal,accepted,expired);
    const uint32_t planTime=micros()-planStart;
    if (!solved) {
        reportFollow(planTime>planBudgetUs ? "IK_DEADLINE" : "NO_SAFE_IK",planTime);
        return;
    }
    if (previewFollow) {
        lastTarget=filtered;
        haveGoalTarget=true;
        approximateGoal=!exact;
        lastGoalAt=now;
        reportFollow(gesture==Gesture::OpenPalm ? "PREVIEW_GOAL_PALM" :
                     gesture==Gesture::ClosedFist ? "PREVIEW_GOAL_FIST" : "PREVIEW_GOAL",planTime);
        return;
    }
    if (sendGoal(goal)) {
        awaitingInitialView=false;
        if (mode!=surface) {
            mode=surface;
            host.printf("LAMP2 MODE %s AUTO\n",modeName());
        }
        if (mode==Mode::Desk) { savedDesk=commanded; haveDesk=true; }
        lastReachable[surfaceIndex]=accepted;
        haveReachable[surfaceIndex]=true;
        lastTarget=filtered;
        haveGoalTarget=true;
        approximateGoal=!exact;
        lastGoalAt=now;
        if (!exact) reportFollow("NEARBY_SAFE_TARGET",planTime);
        host.printf("LAMP2 GOAL %d %d %d %d %lu gesture=%u\n",
                      commanded[0],commanded[1],commanded[2],commanded[3],
                      static_cast<unsigned long>(planTime),static_cast<unsigned>(gesture));
    } else if (!fault) {
        reportFollow("GOAL_OUTSIDE_ENVELOPE",planTime);
    }
}

void parse(char *line) {
    char *separator=strrchr(line,'*');
    if (!separator || strlen(separator+1)!=4) return;
    char *end;
    const unsigned long checksum=strtoul(separator+1,&end,16);
    if (*end || checksum!=crc16(line,separator-line)) return;
    *separator=0;
    if (!strcmp(line,"HELLO")) {
        stopMotion();
        setLight(0);
        connected=true;
        haveSequence=false;
        pendingFrame=false;
        previewFollow=false;
        manualModeHold=false;
        lastFollowReport=nullptr;
        homeAnchorValid=false;
        previousGesture=Gesture::None;
        previousFrame=0;
        victoryLatched=false;
        host.println("LAMP2 READY");
        return;
    }
    if (!connected) return;
    if (!armed && (!strcmp(line,"PREVIEW_DESK") || !strcmp(line,"PREVIEW_SPHERE"))) {
        mode=!strcmp(line,"PREVIEW_DESK") ? Mode::Desk : Mode::Sphere;
        previewFollow=true;
        clearTarget();
        host.printf("LAMP2 PREVIEW %s\n",modeName());
        return;
    }
    if (!strcmp(line,"SET_HOME")) { captureHome(); return; }
    if (!strcmp(line,"REALIGN_HOME")) { captureHome(true); return; }
    if (!strcmp(line,"RECOVER_HOME")) {
        if (armed || !homeRealignment.recover(bus)) host.println("LAMP2 HOME_REFUSED RECOVERY_REQUIRED");
        else {
            haveFeedback=false;
            homeAnchorValid=false;
            host.println("LAMP2 HOME_RECOVERED");
        }
        return;
    }
    if (!strcmp(line,"STATUS")) {
        host.printf("LAMP2 SERVO_BUS ID1=%s ID2=%s ID3=%s ID4=%s\n",
                    feedbackStatusName(bus.status(1)), feedbackStatusName(bus.status(2)),
                    feedbackStatusName(bus.status(3)), feedbackStatusName(bus.status(4)));
        return;
    }
    if (!strcmp(line,"PROBE_SERVOS")) {
        if (armed) return;
        for (int id=1;id<=4;++id) {
            int raw;
            const FeedbackStatus status=bus.probe(id,raw);
            host.printf("LAMP2 SERVO_PROBE ID=%d status=%s raw=%d\n",
                        id, feedbackStatusName(status), raw);
        }
        return;
    }
    if (!strcmp(line,"ARM")) {
        if (previewFollow) host.println("LAMP2 ARM_REFUSED PREVIEW_ACTIVE");
        else armMotion();
        return;
    }
    if (!strcmp(line,"STOP")) {
        pendingFrame=false;
        previewFollow=false;
        stopMotion();
        setLight(0);
        connected=false;
        return;
    }
    Frame next{};
    unsigned long number;
    unsigned gesture;
    int consumed=0;
    if (sscanf(line,"F %lu %u %f %f %f %d %d %d %d%n",&number,&gesture,
               &next.ray.x,&next.ray.y,&next.ray.z,
               &next.cameraRaw[0],&next.cameraRaw[1],&next.cameraRaw[2],&next.cameraRaw[3],
               &consumed)!=9 || line[consumed] || number>UINT32_MAX ||
        gesture>static_cast<unsigned>(Gesture::ClosedFist)) return;
    next.number=static_cast<uint32_t>(number);
    next.gesture=static_cast<Gesture>(gesture);
    if (haveSequence && static_cast<int32_t>(next.number-sequence)<=0) return;
    const float rayLength=norm(next.ray);
    next.hasTrackingRay=(next.gesture==Gesture::Point || next.gesture==Gesture::OpenPalm ||
                         next.gesture==Gesture::ClosedFist) && next.ray.x>0 &&
                        std::isfinite(rayLength) && rayLength>=.95f && rayLength<=1.05f &&
                        rawInRange(next.cameraRaw);
    if (next.gesture==Gesture::Point && !next.hasTrackingRay) {
        if (armed || previewFollow) reportFollow("INVALID_POINT");
        return;
    }
    sequence=next.number;
    haveSequence=true;
    lastFrame=millis();
    frame=next;
    pendingFrame=true;
}

void readHost() {
    for (int i=0;i<256 && host.available();++i) {
        int value=host.read();
        if (value=='\n') {
            if (!overflow) { input[filled]=0; parse(input); }
            filled=0;
            overflow=false;
        } else if (value!='\r') {
            if (filled<sizeof(input)-1 && value>=32 && value<=126) input[filled++]=value;
            else overflow=true;
        }
    }
}
}  // namespace

void setup() {
    pinMode(lightPin,OUTPUT);
    digitalWrite(lightPin,LOW);
    pwmReady=ledcAttach(lightPin,5000,8);
    setLight(0);
    host.begin(115200,SERIAL_8N1,piRx,piTx);
    bus.begin();
    homeRealignment.begin();
}

void loop() {
    readHost();
    uint32_t now=millis();
    if (connected && haveSequence && now-lastFrame>linkTimeout) {
        stopMotion();
        setLight(0);
        connected=false;
        pendingFrame=false;
        previewFollow=false;
        host.println("LAMP2 TIMEOUT");
    }
    if (now-lastFeedback>=feedbackPeriod) measureServos(now);
    if (transitioning) {
        int error=0;
        for (int i=0;i<4;++i) error=std::max(error,std::abs(commanded[i]-measured[i]));
        if (error<=8) {
            finishViewTransition(now);
        } else if (now-transitionStart>transitionTimeout) {
            const auto active=[](bool value) { return value; };
            const bool healthy=haveFeedback && std::none_of(hot,hot+4,active) &&
                               std::none_of(loaded,loaded+4,active);
            if (healthy && approximateViewReached(destination,measured,commanded) && sendGoal(measured)) {
                host.printf("LAMP2 VIEW_APPROXIMATE max_error_counts=%d\n",error);
                finishViewTransition(now);
            } else if (armed) {
                for (int i=0;i<4;++i)
                    host.printf("LAMP2 TRANSITION_ERROR ID%d goal=%d actual=%d load=%d\n",
                                i+1,commanded[i],measured[i],feedback[i].load);
                latchFault("VIEW_TRANSITION_TIMEOUT");
            }
        }
    }
    if (pendingFrame) {
        pendingFrame=false;
        processFrame(frame,now);
    }
    delay(1);
}
