#pragma once

#include <math.h>

// radius is the maximum distance of the object's centre from (cx, cy).
// Return the outward speed removed by the wall, for impact feedback.
inline float constrain_to_circle(float& x, float& y,
                                 float& vx, float& vy,
                                 float cx, float cy, float radius,
                                 float restitution)
{
    if (radius <= 0.0f) return 0.0f;

    const float dx = x - cx;
    const float dy = y - cy;
    const float d2 = dx * dx + dy * dy;
    if (d2 <= radius * radius) return 0.0f;

    const float invDistance = 1.0f / sqrtf(d2);
    const float nx = dx * invDistance;
    const float ny = dy * invDistance;

    x = cx + nx * radius;
    y = cy + ny * radius;

    const float outwardSpeed = vx * nx + vy * ny;
    if (outwardSpeed > 0.0f) {
        const float impulse = (1.0f + restitution) * outwardSpeed;
        vx -= impulse * nx;
        vy -= impulse * ny;
        return outwardSpeed;
    }

    return 0.0f;
}
