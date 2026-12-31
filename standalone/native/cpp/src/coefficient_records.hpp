// The coefficient compiler's request and result: their field lists for JSON, and the request's cache key.
#pragma once

#include <string>

#include "codec.hpp"
#include "key_bytes.hpp"
#include "pkc/canonical.hpp"
#include "pkc/coefficients.hpp"
#include "scene/records.hpp"

namespace pkc::codec {

PKC_RECORD(ContactState);
PKC_RECORD(CoefficientRequest);
PKC_RECORD(CompiledMovement);
PKC_RECORD(Coefficients);

template <class R, class V>
void describe(R& c, V& v, ContactState*) {
    v.req("state", c.state);
    v.req("axis", c.axis);
}

template <class R, class V>
void describe(R& r, V& v, CoefficientRequest*) {
    v.req("grounded", r.grounded);
    v.req("jump", r.jump);
    v.req("inputs", r.inputs);
    v.req("sharedMovement", r.shared_movement);
    v.req("contacts", r.contacts);
    v.opt("sneak", r.sneak);
    v.opt("pressedTicks", r.pressed_ticks);
    v.req("previousHorizontalCollision", r.previous_horizontal_collision);
}

template <class R, class V>
void describe(R& m, V& v, CompiledMovement*) {
    v.req("profile", m.profile);
    v.req("compiler", m.compiler);
    v.req("horizontalCollision", m.horizontal_collision);
    v.req("ground", m.ground);
    v.req("sprinting", m.sprinting);
    v.req("airSprinting", m.air_sprinting);
    v.req("moveForward", m.move_forward);
    v.req("moveStrafe", m.move_strafe);
}

template <class R, class V>
void describe(R& c, V& v, Coefficients*) {
    v.req("magnitude", c.magnitude);
    v.req("friction", c.friction);
    v.req("base", c.base);
    v.opt("movement", c.movement);
    v.req("model", c.label);
}

}  // namespace pkc::codec

namespace pkc {

// The key a request's compiled coefficients are cached by.
inline std::string coefficients_key(const CoefficientRequest& request) {
    codec::KeyBytes key;
    key.fields(request);
    return sha256_hex(key.bytes);
}

}  // namespace pkc
