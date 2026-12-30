#pragma once
// Gesture detector adapted from GPL-3.0 FarCry2VR, mod/src/common/arm_swing.h (7fab630).
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace dlvr::armsprint {
namespace tracking {
struct Vec3 { float x = 0, y = 0, z = 0; };
inline Vec3 Add(Vec3 a, Vec3 b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
inline Vec3 Subtract(Vec3 a, Vec3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
inline Vec3 Scale(Vec3 a, float s) { return {a.x*s, a.y*s, a.z*s}; }
inline float DotProduct(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
}
using tracking::Vec3;
struct ArmSwingInput {
    bool allowed=false, tracked=false;
    double seconds=0; // pose-sample clock; caller checks physical input freshness separately
    std::uint64_t sequence=0, generation=0, handGeneration[2]{};
    Vec3 head{},hand[2]{},forward{0,0,-1}; // unfiltered OpenXR LOCAL metres; +Y up
};

enum class ArmSwingReason : unsigned {
    NotAllowed,Tracking,InvalidSample,Continuity,Duplicate,Primed,Moving,Pause,
    TooShort,TooSlow,TooSmall,Unbalanced,RigidMotion,Stroke,
    SpeedJump,Clock,Generation,Stale,Replay,Count
};
inline const char* ArmSwingReasonName(ArmSwingReason reason) {
    static const char* const names[]={"notAllowed","tracking","invalid","continuity","duplicate","primed",
        "moving","pause","short","slow","small","unbalanced","rigid","stroke",
        "speedJump","clock","generation","stale","replay"};
    const auto n=unsigned(reason);return n<unsigned(ArmSwingReason::Count)?names[n]:"unknown";
}
struct ArmSwingDiagnostics {
    ArmSwingReason reason=ArmSwingReason::Primed;
    float strokeSeconds=0,leftTravel=0,rightTravel=0,spanVariation=0,leftSpeed=0,rightSpeed=0;
    float rawLeftSpeed=0,rawRightSpeed=0;
    unsigned completedStrokes=0;
    bool opposed=false,active=false;
};

// Requests only the native sprint button. The caller owns forward-stick intent,
// gameplay eligibility, movement and stamina. Filtering below is gesture-only.
class ArmSwingSprint {
    bool have=false,active=false,stroke=false;
    std::uint64_t sequence=0,generation=0,handGeneration[2]{};
    double last=0,lastPoll=0,strokeAt=0,lastMotion=0,lastQualified=0;
    Vec3 previous[2]{},filtered[2]{},start[2]{},axis{};
    float travel[2]{},span=0,spanLow=0,spanHigh=0;
    unsigned strokes=0;
    ArmSwingDiagnostics diagnostic{};
    static bool Finite(Vec3 v) {
        return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z);
    }
    static float Length(Vec3 v) { return std::sqrt(tracking::DotProduct(v,v)); }
    bool Cancel(ArmSwingReason reason) { Reset();diagnostic.reason=reason;return false; }
    void Start(Vec3 direction,double seconds) {
        axis=tracking::Scale(direction,1/Length(direction));stroke=true;strokeAt=seconds;
        start[0]=filtered[0];start[1]=filtered[1];travel[0]=travel[1]=0;spanLow=spanHigh=span;
    }
public:
    void Reset() { *this={}; }
    ArmSwingDiagnostics Diagnostics() const { return diagnostic; }
    bool Update(const ArmSwingInput& in) {
        using namespace tracking;
        diagnostic={};
        if(!in.allowed) return Cancel(ArmSwingReason::NotAllowed);
        if(!in.tracked) return Cancel(ArmSwingReason::Tracking);
        if(!in.sequence || !std::isfinite(in.seconds) || !Finite(in.head)
            || !Finite(in.hand[0]) || !Finite(in.hand[1]) || !Finite(in.forward))
            return Cancel(ArmSwingReason::InvalidSample);
        Vec3 relative[2]={Subtract(in.hand[0],in.head),Subtract(in.hand[1],in.head)};
        if(Length(relative[0])>1.5f || Length(relative[1])>1.5f)
            return Cancel(ArmSwingReason::InvalidSample);
        auto resetReason=ArmSwingReason::Count;
        if(have) {
            if(generation!=in.generation || handGeneration[0]!=in.handGeneration[0]
                || handGeneration[1]!=in.handGeneration[1]) resetReason=ArmSwingReason::Generation;
            else if(in.seconds<lastPoll) resetReason=ArmSwingReason::Clock;
            else if(in.sequence<sequence) resetReason=ArmSwingReason::Replay;
            else if(in.seconds-last>.1) resetReason=ArmSwingReason::Stale;
        }
        const bool discontinuity=resetReason!=ArmSwingReason::Count;
        if(discontinuity) Reset();
        lastPoll=in.seconds;
        if(have && in.sequence==sequence) {
            diagnostic.reason=ArmSwingReason::Duplicate;diagnostic.active=active;return active;
        }
        if(!have) {
            have=true;sequence=in.sequence;generation=in.generation;
            for(int h=0;h<2;++h) { handGeneration[h]=in.handGeneration[h];previous[h]=filtered[h]=relative[h]; }
            span=Length(Subtract(relative[0],relative[1]));last=in.seconds;
            diagnostic.reason=discontinuity?resetReason:ArmSwingReason::Primed;return false;
        }
        const double dt=in.seconds-last;
        // Distinct pose sequences may share one XR prediction/host timestamp.
        // Do not integrate their displacement twice or renew any stroke timeout.
        if(dt==0) { sequence=in.sequence;diagnostic.reason=ArmSwingReason::Duplicate;diagnostic.active=active;return active; }
        if(dt<0) return Cancel(ArmSwingReason::Clock);
        const float rawSpeed[2]={Length(Subtract(relative[0],previous[0]))/float(dt),
            Length(Subtract(relative[1],previous[1]))/float(dt)};
        // This is a tracking-jump sanity ceiling, not a running-speed target:
        // a 0.5 m, 2.5 Hz arm swing already peaks at 7.85 m/s before vertical
        // travel. Keep room for vigorous 3D motion without admitting teleports.
        if(!std::isfinite(rawSpeed[0]) || !std::isfinite(rawSpeed[1]) || rawSpeed[0]>12.f || rawSpeed[1]>12.f) {
            Cancel(ArmSwingReason::SpeedJump);
            diagnostic.rawLeftSpeed=rawSpeed[0];diagnostic.rawRightSpeed=rawSpeed[1];return false;
        }
        diagnostic.rawLeftSpeed=rawSpeed[0];diagnostic.rawRightSpeed=rawSpeed[1];
        Vec3 velocity[2];float speed[2];
        const float alpha=1-std::exp(-float(dt)/.035f);
        for(int h=0;h<2;++h) {
            const auto next=Add(filtered[h],Scale(Subtract(relative[h],filtered[h]),alpha));
            velocity[h]=Scale(Subtract(next,filtered[h]),1/float(dt));speed[h]=Length(velocity[h]);
            filtered[h]=next;
        }
        // Filter the invariant distance itself: filtering rotating hand vectors
        // would contract their span and could mistake a body turn for a stroke.
        span+=(Length(Subtract(relative[0],relative[1]))-span)*alpha;
        const bool opposed=speed[0]>=.12f && speed[1]>=.12f
            && DotProduct(velocity[0],velocity[1])<-.15f*speed[0]*speed[1];
        diagnostic.leftSpeed=speed[0];diagnostic.rightSpeed=speed[1];diagnostic.opposed=opposed;
        diagnostic.reason=opposed?ArmSwingReason::Moving:ArmSwingReason::Pause;
        if(opposed) lastMotion=in.seconds;
        if(!stroke && opposed) Start(Subtract(velocity[0],velocity[1]),in.seconds);
        if(stroke) {
            const float left=DotProduct(Subtract(filtered[0],start[0]),axis);
            const float right=-DotProduct(Subtract(filtered[1],start[1]),axis);
            travel[0]=std::max(travel[0],left);travel[1]=std::max(travel[1],right);
            spanLow=std::min(spanLow,span);spanHigh=std::max(spanHigh,span);
            const double duration=in.seconds-strokeAt;
            diagnostic.strokeSeconds=float(duration);diagnostic.leftTravel=travel[0];diagnostic.rightTravel=travel[1];
            diagnostic.spanVariation=spanHigh-spanLow;
            // Hold this axis for the entire stroke. A brief opposing sample or
            // an asynchronous hand reversal cannot redefine the frame/reset it.
            const bool reversed=opposed && DotProduct(velocity[0],axis)<-.08f
                && DotProduct(velocity[1],axis)>.08f && travel[0]-left>=.018f && travel[1]-right>=.018f;
            if(reversed) {
                const float shortest=std::min(travel[0],travel[1]),longest=std::max(travel[0],travel[1]);
                auto reason=ArmSwingReason::Stroke;
                if(duration<.14) reason=ArmSwingReason::TooShort;
                else if(duration>.85) reason=ArmSwingReason::TooSlow;
                else if(shortest<.055f) reason=ArmSwingReason::TooSmall;
                else if(shortest<longest*.25f) reason=ArmSwingReason::Unbalanced;
                else if(spanHigh-spanLow<.008f) reason=ArmSwingReason::RigidMotion;
                diagnostic.reason=reason;
                if(reason==ArmSwingReason::Stroke) { ++strokes;lastQualified=in.seconds;if(strokes>=1) active=true; }
                else { strokes=0;if(longest<.04f) active=false; }
                Start(Subtract(velocity[0],velocity[1]),in.seconds);
            } else if(duration>.85) {
                diagnostic.reason=ArmSwingReason::TooSlow;stroke=false;strokes=0;
            }
        }
        // Keep normal reversal pauses; neither tiny shaking nor indefinite
        // opposed movement without qualified cadence can hold sprint latched.
        if(in.seconds-lastMotion>.20 || (active && in.seconds-lastQualified>.75)) {
            active=false;strokes=0;stroke=false;
        }
        for(int h=0;h<2;++h) previous[h]=relative[h];
        last=in.seconds;sequence=in.sequence;
        diagnostic.completedStrokes=strokes;diagnostic.active=active;
        return active;
    }
};

// Keeps an established run alive across short gesture dropouts (a hand leaving
// tracking, one weak stroke). The caller Reset()s it on stick release, menus etc.
class SprintHold {
public:
    static constexpr double kHoldSeconds = 0.7;
    void Reset() { *this = {}; }
    // After a landing: allow one hold period for the arm swing to be picked up again.
    void Resume() { held_ = resume_ = true; }
    bool Step(bool gesture, bool handsAllowed, double seconds)
    {
        if (!handsAllowed) { Reset(); return false; }
        if (resume_) { resume_ = false; last_ = seconds; }
        if (gesture) { held_ = true; last_ = seconds; return true; }
        held_ = held_ && seconds >= last_ && seconds - last_ < kHoldSeconds;
        return held_;
    }
private:
    bool held_ = false, resume_ = false;
    double last_ = 0;
};

// Keeps a run going through a jump or a drop, whatever the hands and forward
// stick do, until the player lands or clicks the stick.
class AirSprint {
public:
    static constexpr std::uint64_t kMaxMs = 5000;   // safety if the in-air flag sticks
    void Reset() { *this = {}; }
    bool Active() const { return active_; }
    // airborne: 1 yes, 0 no, -1 unreadable. landed is set on the poll that touches down.
    bool Step(bool running, int airborne, bool stickClick, std::uint64_t nowMs, bool& landed)
    {
        landed = false;
        if (airborne != 1 || stickClick) {
            landed = active_ && airborne == 0 && !stickClick;
            active_ = false;
            if (airborne == 0) { spent_ = false; }
            return false;
        }
        if (!active_ && running && !spent_) { active_ = true; began_ = nowMs; }
        if (active_ && nowMs - began_ >= kMaxMs) { active_ = false; spent_ = true; }
        return active_;
    }
private:
    bool active_ = false, spent_ = false;
    std::uint64_t began_ = 0;
};

// Jump: trigger on upward arm velocity, modelled on VRlegs' smooth parkour feel.
// Hands arm when both dip below chest level, then fire when both thrust upward
// fast enough together - but only after rising a minimum distance from their
// lowest point. Standing still with hands at waist won't jump; a deliberate
// upward thrust is required.
// Heights are relative to the head, so standing up does nothing.
class ArmSwingJump {
public:
    // Hands must start at least this far below head to arm the jump (chest level).
    float kArmBelowHead = 0.20f;
    // Upward velocity each hand must exceed (m/s) for the jump to fire.
    float kUpVelocity = 3.0f;
    // Each hand must rise at least this far (m) from its lowest point before
    // velocity can trigger - prevents random walking-arm jitter from firing.
    float kMinRise = 0.08f;
    // Time window (seconds) over which vertical velocity is averaged.
    double kVelWindow = 0.10;
    // Cooldown after a jump fires before re-arming is allowed (seconds).
    double kCooldown = 0.40;
    // Max seconds armed without firing before disarming.
    double kMaxArmTime = 1.50;
    // Input buffer window (seconds). When armed and hands start moving up,
    // the buffer remembers the peak velocity. If both hands then rise from
    // low AND peak velocity exceeded kUpVelocity within this window, the
    // jump fires. 0 = no buffer (default OFF).
    double kJumpBufferSeconds = 0.00;

    void Configure(float armBelowHead, float upVelocity, float minRise,
                   double velWindow, double cooldown, double maxArmTime,
                   double jumpBufferSeconds = 0.00)
    {
        kArmBelowHead = armBelowHead;
        kUpVelocity = upVelocity;
        kMinRise = minRise;
        kVelWindow = velWindow;
        kCooldown = cooldown;
        kMaxArmTime = maxArmTime;
        kJumpBufferSeconds = jumpBufferSeconds;
    }

    void Reset()
    {
        armed_ = false;
        cooldownUntil_ = 0;
        hands_[0] = {};
        hands_[1] = {};
    }
    // True once per qualifying jump.
    bool Update(const ArmSwingInput& in)
    {
        if (!in.allowed || !in.tracked || !std::isfinite(in.seconds)) { Reset(); return false; }

        const double now = in.seconds;
        const float y[2] = { in.hand[0].y - in.head.y, in.hand[1].y - in.head.y };
        if (!std::isfinite(y[0]) || !std::isfinite(y[1])) { Reset(); return false; }

        // While in cooldown, wait for both hands to drop below the arming threshold
        // before re-arming is allowed.
        if (now < cooldownUntil_) {
            if (y[0] >= -kArmBelowHead || y[1] >= -kArmBelowHead) {
                return false;  // still above threshold, keep waiting
            }
            cooldownUntil_ = 0;  // hands dropped low enough, cooldown can end
        }

        if (!armed_) {
            // Arm when both hands are below the arming threshold.
            if (y[0] < -kArmBelowHead && y[1] < -kArmBelowHead) {
                armed_ = true;
                for (int h = 0; h < 2; ++h) {
                    hands_[h].lowY = y[h];
                    hands_[h].prevY = y[h];
                    hands_[h].prevTime = now;
                    hands_[h].armTime = now;
                    hands_[h].hasPrev = true;
                    hands_[h].risenFromLow = false;
                    hands_[h].peakVel = 0;
                }
            }
            return false;
        }

        // Armed: track the lowest point and whether each hand has risen enough.
        for (int h = 0; h < 2; ++h) {
            hands_[h].lowY = std::min(hands_[h].lowY, y[h]);
            if (y[h] - hands_[h].lowY >= kMinRise) hands_[h].risenFromLow = true;
        }

        // Compute smoothed vertical velocity over kVelWindow.
        float vel[2] = {0.f, 0.f};
        for (int h = 0; h < 2; ++h) {
            const double dt = now - hands_[h].prevTime;
            if (dt > 0.0 && dt < 0.5 && hands_[h].hasPrev) {
                vel[h] = (y[h] - hands_[h].prevY) / float(dt);  // positive = moving up
            }
            hands_[h].prevY = y[h];
            hands_[h].prevTime = now;
            hands_[h].hasPrev = true;
            // Track peak upward velocity since arming (for jump buffer).
            if (vel[h] > hands_[h].peakVel) hands_[h].peakVel = vel[h];
        }

        // Max arm time exceeded: disarm without firing.
        if (now - hands_[0].armTime > kMaxArmTime || now - hands_[1].armTime > kMaxArmTime) {
            armed_ = false;
            return false;
        }

        // Jump fires when both hands have risen from their low point AND are
        // moving upward fast enough. With a buffer (> 0), peak velocity within
        // the buffer window since arming also qualifies.
        bool velocityNow = (vel[0] > kUpVelocity && vel[1] > kUpVelocity);
        bool velocityPeak = (kJumpBufferSeconds > 0.0 &&
            hands_[0].peakVel > kUpVelocity && hands_[1].peakVel > kUpVelocity &&
            (now - hands_[0].armTime <= kJumpBufferSeconds ||
             now - hands_[1].armTime <= kJumpBufferSeconds));

        if (hands_[0].risenFromLow && hands_[1].risenFromLow &&
            (velocityNow || velocityPeak)) {
            armed_ = false;
            cooldownUntil_ = now + kCooldown;
            return true;
        }

        return false;
    }
private:
    struct HandTrack {
        float lowY = 0;          // lowest Y since arming
        float prevY = 0;
        double prevTime = 0;
        double armTime = 0;      // when this hand armed
        bool hasPrev = false;
        bool risenFromLow = false;  // hand has risen at least kMinRise from lowY
        float peakVel = 0;       // max upward velocity since arming
    };

    bool armed_ = false;
    double cooldownUntil_ = 0;
    HandTrack hands_[2];
};

// Dying Light's native sprint action is a toggle. Keep each edge visible to
// the game and only send a stop for a sprint this gesture started.
class SprintButton {
public:
    bool Step(bool eligible, bool manualDown, bool wantsSprint, bool nativeSprinting, std::uint64_t nowMs)
    {
        if (!eligible || manualDown) { *this = {}; return false; }
        if (pulsing_) {
            if (nowMs >= began_ && nowMs - began_ < 85) { return true; }
            pulsing_ = false;
            releasedAt_ = nowMs;
            return false;
        }
        if (releasedAt_ && nowMs >= releasedAt_ && nowMs - releasedAt_ < 32) { return false; }
        if (wantsSprint && !wanted_ && !nativeSprinting) {
            began_ = nowMs;
            pulsing_ = ownsSprint_ = true;
        } else if (!wantsSprint && wanted_ && ownsSprint_) {
            if (nativeSprinting) { began_ = nowMs; pulsing_ = true; }
            else { pulsing_ = false; }
            ownsSprint_ = false;
        }
        wanted_ = wantsSprint;
        return pulsing_;
    }

private:
    bool wanted_ = false, ownsSprint_ = false, pulsing_ = false;
    std::uint64_t began_ = 0, releasedAt_ = 0;
};
}
