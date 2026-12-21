#pragma once

#include "../flip.h"
#include <cmath>
#include <cstring>

namespace waveshare
{
namespace bottle
{
    // A square normalized tank with the same proportions as the LCD.
    constexpr int GRID_SIZE = 32;
    constexpr int PIXEL_GRID_SIZE = 24;
    constexpr float SIM_SIZE = 1.0f;
    constexpr float RIM_PIXELS = 2.0f;
    constexpr float MAX_ACCEL_G = 2.0f;

    inline void configureCircularTank(FlipFluid* fluid, int screenSize,
                                      int gridSize = GRID_SIZE)
    {
        if (!fluid || screenSize <= 0 || gridSize <= 0) return;
        // flip_create() adds one cell of padding on each side. The
        // visible cells occupy [h, h + span] in simulation units.
        const float h = SIM_SIZE / (gridSize + 1);
        const float span = gridSize * h;
        const float center = h + span * 0.5f;
        const float radius = span * (0.5f - RIM_PIXELS / screenSize);
        flip_set_circle(fluid, center, center, radius);
    }

    // Main loop already filters and maps acceleration to screen axes.
    // Bottle uses normalized tank units, not FLIP's pixel-sized units.
    inline float gravityInG(float mappedGravity, float gravityStrength)
    {
        if (!std::isfinite(mappedGravity) ||
            !std::isfinite(gravityStrength) || gravityStrength <= 0.0f)
        {
            return 0.0f;
        }

        const float g = mappedGravity / gravityStrength;
        return fmaxf(-MAX_ACCEL_G, fminf(MAX_ACCEL_G, g));
    }

    // Gesture distances are measured in screen pixels, but velocities
    // must use the Bottle solver's normalized tank units per second.
    constexpr float SPLASH_RADIUS_PX = 60.0f;
    constexpr float SPLASH_SPEED = 2.4f;
    constexpr float DRAG_RADIUS_PX = 36.0f;
    constexpr float MAX_DRAG_SPEED = 2.8f;
    constexpr float MAX_DRAG_IMPULSE = 0.9f;
    constexpr float DRAG_COUPLING = 0.5f;
    constexpr float MAX_TOUCH_SPEED = 3.5f;

    inline float visibleSpan(int gridSize = GRID_SIZE)
    {
        return gridSize * (SIM_SIZE / (gridSize + 1));
    }

    inline float simToPixel(float position, int screenSize, int gridSize = GRID_SIZE)
    {
        const float h = SIM_SIZE / (gridSize + 1);
        return (position - h) * screenSize / visibleSpan(gridSize);
    }

    // Accumulate one particle into exactly one visible pixel cell.
    // The caller owns a persistent gridSize * gridSize buffer.
    inline void accumulatePixelGrid(FlipFluid* fluid, float* grid, int gridSize)
    {
        if (!grid || gridSize <= 0) return;
        std::memset(grid, 0, sizeof(float) * gridSize * gridSize);
        if (!fluid) return;

        int count = 0;
        float* pos = nullptr;
        flip_get_particles(fluid, &count, &pos, nullptr);
        if (!pos || count <= 0) return;

        const float h = SIM_SIZE / (gridSize + 1);
        const float invH = 1.0f / h;

        for (int i = 0; i < count; ++i)
        {
            const float x = (pos[2*i] - h) * invH;
            const float y = (pos[2*i+1] - h) * invH;
            if (!std::isfinite(x) || !std::isfinite(y)) continue;
            // Clamp at the edge before converting to an integer.
            const int col = (int)fmaxf(0.0f, fminf(gridSize - 1.0f, x));
            const int row = (int)fmaxf(0.0f, fminf(gridSize - 1.0f, y));
            grid[col * gridSize + row] += 1.0f;
        }
    }

    inline bool validPoint(float x, float y, int screenSize)
    {
        return screenSize > 0 && x >= 0.0f && y >= 0.0f &&
               x < screenSize && y < screenSize;
    }

    inline void limitVector(float& x, float& y, float limit)
    {
        const float squaredSpeed = x*x + y*y;
        if (squaredSpeed > limit*limit)
        {
            const float scale = limit / sqrtf(squaredSpeed);
            x *= scale;
            y *= scale;
        }
    }

    // A tap pushes only nearby particles, not the entire tank.
    inline int splash(FlipFluid* fluid, float x, float y, int screenSize,
                      int gridSize = GRID_SIZE)
    {
        if (!fluid || gridSize <= 0 || !validPoint(x, y, screenSize)) return 0;

        int count = 0;
        float* pos = nullptr;
        float* vel = nullptr;
        flip_get_particles(fluid, &count, &pos, &vel);
        if (!pos || !vel || count <= 0) return 0;

        int affected = 0;
        const float radiusSq = SPLASH_RADIUS_PX * SPLASH_RADIUS_PX;
        for (int i = 0; i < count; ++i)
        {
            const float dx = simToPixel(pos[2*i], screenSize, gridSize) - x;
            const float dy = simToPixel(pos[2*i+1], screenSize, gridSize) - y;
            const float d2 = dx*dx + dy*dy;
            if (!(d2 > 0.0001f && d2 < radiusSq)) continue;

            const float d = sqrtf(d2);
            const float impulse = SPLASH_SPEED * (1.0f - d / SPLASH_RADIUS_PX);
            vel[2*i] += dx / d * impulse;
            vel[2*i+1] += dy / d * impulse;
            limitVector(vel[2*i], vel[2*i+1], MAX_TOUCH_SPEED);
            ++affected;
        }
        return affected;
    }

    // Apply directional stirring along the complete observed finger path.
    // Particle positions are untouched; the circular solver handles collisions.
    inline int drag(FlipFluid* fluid, float fromX, float fromY,
                    float toX, float toY, uint32_t elapsedMs, int screenSize,
                    int gridSize = GRID_SIZE)
    {
        if (!fluid || gridSize <= 0 || !validPoint(fromX, fromY, screenSize) ||
            !validPoint(toX, toY, screenSize)) return 0;

        const float dx = toX - fromX;
        const float dy = toY - fromY;
        const float travelSq = dx*dx + dy*dy;
        if (travelSq < 1.0f) return 0;

        const float elapsed = fmaxf(elapsedMs * 0.001f, 0.016f);
        const float unitsPerPixel = visibleSpan(gridSize) / screenSize;
        float targetVX = dx * unitsPerPixel / elapsed;
        float targetVY = dy * unitsPerPixel / elapsed;
        limitVector(targetVX, targetVY, MAX_DRAG_SPEED);

        int count = 0;
        float* pos = nullptr;
        float* vel = nullptr;
        flip_get_particles(fluid, &count, &pos, &vel);
        if (!pos || !vel || count <= 0) return 0;

        int affected = 0;
        const float radiusSq = DRAG_RADIUS_PX * DRAG_RADIUS_PX;
        for (int i = 0; i < count; ++i)
        {
            const float px = simToPixel(pos[2*i], screenSize, gridSize) - fromX;
            const float py = simToPixel(pos[2*i+1], screenSize, gridSize) - fromY;
            const float t = fmaxf(0.0f, fminf(1.0f, (px*dx + py*dy) / travelSq));
            const float ox = px - t*dx;
            const float oy = py - t*dy;
            const float d2 = ox*ox + oy*oy;
            if (!(d2 < radiusSq)) continue;

            const float weight = 1.0f - sqrtf(d2) / DRAG_RADIUS_PX;
            float impulseX = (targetVX - vel[2*i]) * DRAG_COUPLING * weight;
            float impulseY = (targetVY - vel[2*i+1]) * DRAG_COUPLING * weight;
            limitVector(impulseX, impulseY, MAX_DRAG_IMPULSE);
            vel[2*i] += impulseX;
            vel[2*i+1] += impulseY;
            limitVector(vel[2*i], vel[2*i+1], MAX_TOUCH_SPEED);
            ++affected;
        }
        return affected;
    }

    // Shared cell edges avoid overlaps/gaps when 240 / 32 is fractional.
    inline int cellEdge(int index, int pixels, int cells)
    {
        return index * pixels / cells;
    }
}
}
