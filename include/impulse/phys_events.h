#pragma once

// ╔══════════════════════════════════════════════════════════════════════════════╗
// ║  phys_events.h — Event listener interface (§9)                              ║
// ╚══════════════════════════════════════════════════════════════════════════════╝

#include <impulse/phys_narrowphase.h>

namespace impulse {

class IPhysEventListener {
public:
    virtual ~IPhysEventListener() = default;

    virtual void onContactBegin(BodyId a, BodyId b, ContactPoint& contact) { PHYS_UNUSED(a); PHYS_UNUSED(b); PHYS_UNUSED(contact); }
    virtual void onContactEnd(BodyId a, BodyId b) { PHYS_UNUSED(a); PHYS_UNUSED(b); }
    virtual void onTriggerBegin(BodyId sensor, BodyId other) { PHYS_UNUSED(sensor); PHYS_UNUSED(other); }
    virtual void onTriggerEnd(BodyId sensor, BodyId other) { PHYS_UNUSED(sensor); PHYS_UNUSED(other); }
    virtual void onJointBreak(JointId joint) { PHYS_UNUSED(joint); }
};

}  // namespace impulse
