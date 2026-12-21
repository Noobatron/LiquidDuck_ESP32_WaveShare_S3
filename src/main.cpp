/**
 * LiquidDuck — ESP32-S3 (M5Cardputer)
 * 旋转互动版：实现鸭子不倒翁动态效果
 */

#include <Arduino.h>
#include <M5GFX.h>
#include <vector>
#include <cmath>
#include "config.h"      
#include "character_assets.h"
#include "flip.h"
#include "hardware/display.h"
#include "hardware/board.h"
#include "hardware/imu.h"
#include "hardware/peripherals.h"

#ifdef LIQUIDDUCK_WAVESHARE
#include "waveshare/waveshare_bottle.h"
#endif

// ─────────────────────────────────────────────────────────────
//  物理模式与数据结构
// ─────────────────────────────────────────────────────────────
enum PhysicsMode { 
    MODE_FLIP, 
    MODE_SOLID_PIXEL, 
    MODE_GRADIENT_PIXEL, 
    MODE_BOTTLE 
};
#if defined(LIQUIDDUCK_WAVESHARE) && defined(LIQUIDDUCK_WAVESHARE_BOTTLE_TEST)
static PhysicsMode currentMode = MODE_BOTTLE;
#else
static PhysicsMode currentMode = MODE_FLIP;
#endif
static int currentCharacterIndex = 0; // 当前角色索引
static uint32_t currentBgColor = COLOR_BG_BLUE; // 当前背景色

static int currentFluidW = FLUID_WIDTH_BOTTLE;
static int currentFluidH = FLUID_HEIGHT_BOTTLE;


// ─────────────────────────────────────────────────────────────
//  数据结构
// ─────────────────────────────────────────────────────────────
struct Duck {
    float x, y;
    float lastX, lastY;
    float vx, vy;
    float angle;    // 当前角度 (度)
    float aVel;     // 角速度
};

static FlipFluid* fluid = nullptr;
struct Cloud {
    float x, y;
    float vx, vy;
    float size;
};
static Cloud clouds[2];
static Duck  duck;
static float imuGX = 0.0f, imuGY = 0.0f;

static inline uint16_t rgb32to16(uint32_t c) {
    uint8_t r = (c >> 16) & 0xFF, g = (c >> 8) & 0xFF, b = (c) & 0xFF;
    return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);
}

void initClouds() {
    for (int i = 0; i < 2; i++) {
        clouds[i].x = random(SCREEN_W);
        clouds[i].y = random(SCREEN_H);
        clouds[i].vx = 0;
        clouds[i].vy = 0;
        // 分化云朵大小：第一朵较大，第二朵更小
        if (i == 0) clouds[i].size = 18.0f + random(7); // 大云 (18-25)
        else        clouds[i].size = 12.0f + random(4);  // 小云 (12-16)
    }
}

void updateClouds(float dt) {
    // 与重力方向 (imuGX, imuGY) 相反的力
    float ax = -imuGX * 0.15f; 
    float ay = -imuGY * 0.15f;
    
    for (int i = 0; i < 2; i++) {
        clouds[i].vx += ax * dt;
        clouds[i].vy += ay * dt;
        clouds[i].vx *= 0.98f; // 阻尼
        clouds[i].vy *= 0.98f;
        
        clouds[i].x += clouds[i].vx * dt;
        clouds[i].y += clouds[i].vy * dt;
        
        // 边界环绕
        float margin = clouds[i].size * 2.0f;
        int cw = (currentMode == MODE_BOTTLE) ? 135 : SCREEN_W;
        int ch = (currentMode == MODE_BOTTLE) ? 240 : SCREEN_H;
        
        // 彻底取消所有轴的环绕逻辑，改为全反弹，确保横竖屏下都不会“穿越”
        if (clouds[i].x < margin / 2.0f) {
            clouds[i].x = margin / 2.0f;
            clouds[i].vx *= -0.5f;
        } else if (clouds[i].x > cw - margin / 2.0f) {
            clouds[i].x = cw - margin / 2.0f;
            clouds[i].vx *= -0.5f;
        }

        if (clouds[i].y < margin / 2.0f) {
            clouds[i].y = margin / 2.0f;
            clouds[i].vy *= -0.5f; 
        } else if (clouds[i].y > ch - margin / 2.0f) {
            clouds[i].y = ch - margin / 2.0f;
            clouds[i].vy *= -0.5f;
        }
    }

    // 云朵间的碰撞处理（1.0f 真实几何边界接触，轻微相撞后产生物理反弹并顺滑飘散荡开）
    float dx = clouds[1].x - clouds[0].x;
    float dy = clouds[1].y - clouds[0].y;
    float d2 = dx*dx + dy*dy;
    float minDist = clouds[0].size + clouds[1].size; // 还原为 1.0f 真实几何边缘接触
    if (d2 < minDist * minDist) {
        float d = sqrtf(d2); if (d < 0.1f) d = 0.1f;
        float overlap = (minDist - d);
        float nx = dx / d, ny = dy / d;
        
        // 1. 物理位置轻微修正以防止穿透（仅做 20% 的硬性推开，保留 80% 作为弹性重合水乳交融的美感）
        clouds[0].x -= nx * overlap * 0.10f; clouds[0].y -= ny * overlap * 0.10f;
        clouds[1].x += nx * overlap * 0.10f; clouds[1].y += ny * overlap * 0.10f;
        
        // 2. 完美的法线动能反弹与轻微逃逸力
        float rvx = clouds[1].vx - clouds[0].vx;
        float rvy = clouds[1].vy - clouds[0].vy;
        float velNormal = rvx * nx + rvy * ny;
        
        // 当两朵云正在相互靠近时，进行法线动量反转反弹
        if (velNormal < 0.0f) {
            float restitution = 0.85f; // 高弹性，相撞时快速弹开
            float impulse = -(1.0f + restitution) * velNormal * 0.5f;
            clouds[0].vx -= nx * impulse; clouds[0].vy -= ny * impulse;
            clouds[1].vx += nx * impulse; clouds[1].vy += ny * impulse;
        }
        
        // 3. 额外注入“微观飘散排斥速度”，即使相对速度为零，也会在碰触瞬间优雅地朝两侧轻轻飘逸荡开
        float floatAwayPush = 12.0f + overlap * 8.0f; // 飘逸推力
        clouds[0].vx -= nx * floatAwayPush; clouds[0].vy -= ny * floatAwayPush;
        clouds[1].vx += nx * floatAwayPush; clouds[1].vy += ny * floatAwayPush;
    }

#ifdef LIQUIDDUCK_WAVESHARE
    if (currentMode == MODE_FLIP) {
        for (int i = 0; i < 2; ++i) {
            // Allow room for both side circles in the cloud sprite.
            const float radius = SCREEN_W * 0.5f - 2.0f - clouds[i].size * 1.6f;
            constrain_to_circle(clouds[i].x, clouds[i].y,
                clouds[i].vx, clouds[i].vy,
                SCREEN_W * 0.5f, SCREEN_H * 0.5f, radius, 0.5f);
        }
    }
#endif
}

void drawClouds(M5Canvas* cv) {
    float rad = duck.angle * (M_PI / 180.0f);
    float s_r = sinf(rad);
    float c_r = cosf(rad);

    for (int i = 0; i < 2; i++) {
        uint16_t color = rgb32to16(0xFFFFFF); // 纯白色，在浅蓝背景下更明亮
        float s = clouds[i].size;
        float cx = clouds[i].x;
        float cy = clouds[i].y;

        // 主圆
        cv->fillCircle(cx, cy, s, color);

        // 旋转两个侧翼圆的偏移量
        // 原始偏移: 左(-s*0.7, s*0.2), 右(s*0.7, s*0.2)
        float offX1 = -s * 0.7f, offY1 = s * 0.2f;
        float offX2 =  s * 0.7f, offY2 = s * 0.2f;

        cv->fillCircle(cx + (offX1 * c_r - offY1 * s_r), cy + (offX1 * s_r + offY1 * c_r), s * 0.8f, color);
        cv->fillCircle(cx + (offX2 * c_r - offY2 * s_r), cy + (offX2 * s_r + offY2 * c_r), s * 0.8f, color);
    }
}

static float flip_h = 0.0f;
static float flip_tank_w = 0.0f;
static float flip_tank_h = 0.0f;
static float flip_scale_x = 1.0f;
static float flip_scale_y = 1.0f;

static inline float sim_to_screen_x(float sim_x) { return (sim_x - flip_h) * flip_scale_x; }
static inline float sim_to_screen_y(float sim_y) { return (sim_y - flip_h) * flip_scale_y; }
static inline float screen_to_sim_x(float sc_x) { return (sc_x / flip_scale_x) + flip_h; }
static inline float screen_to_sim_y(float sc_y) { return (sc_y / flip_scale_y) + flip_h; }



static FlipFluid* bottleFluid = nullptr;
static float* bottleGrid = nullptr;

static const int PIXEL_PALETTE_COUNT = 8;
static const uint32_t PIXEL_PALETTES[PIXEL_PALETTE_COUNT][7] = {
    { 0x000500, 0x002200, 0x004400, 0x008800, 0x00CC00, 0x00FF00, 0x88FF88 }, // 黑客帝国绿 (Matrix Hacker)
    { 0x050005, 0x220033, 0x550066, 0x990099, 0xFF00FF, 0x00FFFF, 0xFFFFFF }, // 霓虹赛博 (Cyberpunk)
    { 0x0C0500, 0x331100, 0x662200, 0x994400, 0xCC6600, 0xFF8800, 0xFFBB66 }, // 经典琥珀 (Amber Terminal)
    { 0x080808, 0x222222, 0x444444, 0x777777, 0xAAAAAA, 0xDDDDDD, 0xFFFFFF }, // 复古黑白 (Classic Mono)
    { 0x0A0000, 0x330000, 0x660000, 0x990000, 0xCC0000, 0xFF0000, 0xFF8888 }, // 猩红警戒 (Blood Red)
    { 0x000511, 0x001133, 0x002266, 0x0044AA, 0x0088FF, 0x00CCFF, 0xAAFFFF }, // 深海蔚蓝 (Deep Sea)
    { 0x08000C, 0x1E002E, 0x3C005C, 0x5A008A, 0x7800B8, 0x39FF14, 0xE5FF00 }, // 生化毒液 (Toxic Venom)
    { 0x0D0B00, 0x332900, 0x5C4A00, 0x856B00, 0xAD8C00, 0xD6AD00, 0xFFF5CC }  // 奢华至臻 (Luxury Gold)
};
static int currentPixelPaletteIndex = 5; // 默认深海蔚蓝 (Deep Sea)

static uint32_t getFluidColor(float density) {
    if (density < 0.1f) return PIXEL_PALETTES[currentPixelPaletteIndex][0];
    float factor = density / 20.0f;
    int idx = (int)(factor * (7 - 1));
    if (idx < 1) idx = 1;
    if (idx >= 7) idx = 7 - 1;
    return PIXEL_PALETTES[currentPixelPaletteIndex][idx];
}

static uint32_t getPixelSolidColor(float density) {
    if (density < 0.1f) return PIXEL_PALETTES[currentPixelPaletteIndex][0];
    return PIXEL_PALETTES[currentPixelPaletteIndex][7 - 2]; // 亮色，p[5]
}

static uint32_t getPixelGradientColor(float density) {
    if (density < 0.5f) return PIXEL_PALETTES[currentPixelPaletteIndex][0];
    float factor = density / 4.0f; // 在 1 到 4 颗粒子汇集时获得完整色阶明暗映射
    int idx = (int)(factor * (7 - 1));
    if (idx < 1) idx = 1;
    if (idx >= 7) idx = 7 - 1;
    return PIXEL_PALETTES[currentPixelPaletteIndex][idx];
}

static void destroyBottleSimulation() {
    if (bottleFluid) {
        flip_destroy(bottleFluid);
        bottleFluid = nullptr;
    }
    if (bottleGrid) {
        free(bottleGrid);
        bottleGrid = nullptr;
    }
}

static bool initFluidForMode(PhysicsMode mode) {
    if (mode == MODE_FLIP)
    {
        destroyBottleSimulation();
        return true;
    }

#ifndef LIQUIDDUCK_WAVESHARE
    // Retain the original StickS3 allocation order.
    destroyBottleSimulation();
#endif

    int gridW = 0;
    int gridH = 0;
    float fillRatio = FLUID_FILL_RATIO_BOTTLE; // 0.45f
    float gravity = 0.0f;
    int pushIters = 1;
    int pressIters = 12;
    float flipRatio = 0.9f;

    if (mode == MODE_BOTTLE) {
#ifdef LIQUIDDUCK_WAVESHARE
        gridW = waveshare::bottle::GRID_SIZE;
        gridH = waveshare::bottle::GRID_SIZE;
#else
        gridW = FLUID_WIDTH_BOTTLE; // 27
        gridH = FLUID_HEIGHT_BOTTLE; // 48
#endif
        gravity = FLUID_GRAVITY_BOTTLE; // 16.0f
        pushIters = 1;
        pressIters = 12;
        flipRatio = FLIP_RATIO_BOTTLE;
    } else if (mode == MODE_SOLID_PIXEL || mode == MODE_GRADIENT_PIXEL) {
#ifdef LIQUIDDUCK_WAVESHARE
        gridW = waveshare::bottle::PIXEL_GRID_SIZE;
        gridH = waveshare::bottle::PIXEL_GRID_SIZE;
#else
        gridW = 14;
        gridH = 24;
#endif
        fillRatio = FLUID_FILL_RATIO_PIXEL;
        gravity = 24.0f;
        pushIters = 1;
        pressIters = 16;
        flipRatio = FLIP_RATIO_PIXEL;
    } else {
        return false;
    }

    float simW = 1.0f;
#ifdef LIQUIDDUCK_WAVESHARE
    simW = waveshare::bottle::SIM_SIZE;
#endif
    const float simH = simW * ((float)gridH / (float)gridW);

    // Build the replacement before releasing the active grid-based mode.
    FlipFluid* nextFluid = flip_create(simW, simH, gridW, gridH, fillRatio);
    float* nextGrid = nextFluid
        ? (float*)malloc(sizeof(float) * gridW * gridH)
        : nullptr;

    if (!nextFluid || !nextGrid)
    {
        flip_destroy(nextFluid);
        free(nextGrid);
        Serial.println("FAIL: Grid simulation allocation");
        return false;
    }

    memset(nextGrid, 0, sizeof(float) * gridW * gridH);
    flip_set_gravity_scale(nextFluid, gravity);
    flip_set_solver_quality(nextFluid, pushIters, pressIters, flipRatio);

#ifdef LIQUIDDUCK_WAVESHARE
    waveshare::bottle::configureCircularTank(nextFluid, SCREEN_W, gridW);
    int particles = 0;
    flip_get_particles(nextFluid, &particles, nullptr, nullptr);
    Serial.printf("Circular %s tank: %d x %d | Particles: %d | Pressure iterations: %d\n",
                  mode == MODE_BOTTLE ? "Bottle" : "Pixel",
                  gridW, gridH, particles, pressIters);
#endif

    destroyBottleSimulation();
    bottleFluid = nextFluid;
    bottleGrid = nextGrid;
    currentFluidW = gridW;
    currentFluidH = gridH;
    return true;
}

static std::vector<uint8_t> particleColors;

// ─── 震动引擎全局状态 ───────────────────────────────────────────
static float    frameEnergy = 0.0f;  // 当前帧累积的碰撞能量
static float    vibrLevel   = 0.0f;  // 经低通滤波后的平滑震动强度输出

static M5Canvas canvas(&hardware::display());
static M5Canvas duckSprite(&hardware::display());
static M5Canvas ballSprites[2][8];

// 更新角色精灵图
void updateCharacterSprite() {
    const CharacterAsset& asset = CHARACTER_REGISTRY[currentCharacterIndex];
    duckSprite.deleteSprite();
    duckSprite.createSprite(asset.width, asset.height);
    duckSprite.setPivot(asset.width / 2, asset.height / 2);
    duckSprite.fillSprite(0x0001); // 透明色索引
    for (int i = 0; i < (asset.width * asset.height); i++) {
        if (asset.pixels[i] != 0x000000) {
            duckSprite.drawPixel(i % asset.width, i / asset.width, asset.pixels[i]);
        }
    }
}

// ─────────────────────────────────────────────────────────────
//  辅助渲染工具
// ─────────────────────────────────────────────────────────────
static uint16_t getBrightened16(uint32_t c, float f) {
    uint8_t r = (uint8_t)min(255.0f, ((c >> 16) & 0xFF) * f);
    uint8_t g = (uint8_t)min(255.0f, ((c >> 8) & 0xFF) * f);
    uint8_t b = (uint8_t)min(255.0f, (c & 0xFF) * f);
    return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);
}

static int currentBallThemeIndex = 0; // 当前海洋球小球主题 (默认 0: Ocean Water)

// 刷新小球精灵图的颜色与高光
void updateBallSprites(int themeIndex) {
    if (themeIndex < 0 || themeIndex >= BALL_THEME_COUNT) themeIndex = 0;
    const BallTheme& theme = BALL_THEMES[themeIndex];
    float pRadius = fluid ? flip_get_particle_radius(fluid) : 3.5f;
    int dia = (int)(pRadius * 2.4f);
    if (dia < 2) dia = 2;

    for (int i = 0; i < 8; i++) {
        uint32_t c = theme.palette[i];
        for (int b = 0; b < 2; b++) {
            if (ballSprites[b][i].width() == 0) {
                ballSprites[b][i].createSprite(dia, dia);
            }
            ballSprites[b][i].fillSprite(0x0001);
            if (b == 1 && theme.speedHighlightWhite) {
                // 超速纯白水花模式 (浪花飞溅效果)
                ballSprites[b][i].fillCircle(dia/2, dia/2, dia/2, rgb32to16(0x96CDFA));
                ballSprites[b][i].fillCircle(dia/2, dia/2, dia/2 - 1, rgb32to16(0xD8EDFD));
                ballSprites[b][i].fillCircle(dia/2 - 1, dia/2 - 1, 2, TFT_WHITE);
            } else {

                float f = (b == 0) ? 1.0f : 1.6f; 
                ballSprites[b][i].fillCircle(dia/2, dia/2, dia/2, getBrightened16(c, f * 0.7f));
                ballSprites[b][i].fillCircle(dia/2, dia/2, dia/2 - 1, getBrightened16(c, f * 1.15f));
                ballSprites[b][i].fillCircle(dia/2 - 1, dia/2 - 1, (b == 0 ? 1 : 2), TFT_WHITE);
            }
        }
    }
}

// 随机切换主题（小球配色、背景色与角色同时随机变换）
void switchTheme() {
    // 1. 随机小球主题
    int oldTheme = currentBallThemeIndex;
    if (BALL_THEME_COUNT > 1) {
        while (currentBallThemeIndex == oldTheme) {
            currentBallThemeIndex = random(BALL_THEME_COUNT);
        }
    }
    updateBallSprites(currentBallThemeIndex);

    // 2. 随机背景色 (精选明亮清爽的高颜值背景色)
    static const uint32_t bgColors[] = {
        COLOR_BG_BLUE, COLOR_BG_ORANGE, COLOR_BG_GREEN, 
        COLOR_BG_CYAN, COLOR_BG_PINK,   COLOR_BG_MINT
    };
    uint32_t oldColor = currentBgColor;
    if (random(2) == 0 && BALL_THEMES[currentBallThemeIndex].defaultBg != 0) {
        currentBgColor = BALL_THEMES[currentBallThemeIndex].defaultBg;
    } else {
        while (currentBgColor == oldColor) {
            currentBgColor = bgColors[random(sizeof(bgColors) / sizeof(bgColors[0]))];
        }
    }
    
    // 3. 随机角色 (确保变化)
    int oldCharIndex = currentCharacterIndex;
    if (CHARACTER_COUNT > 1) {
        while (currentCharacterIndex == oldCharIndex) {
            currentCharacterIndex = random(CHARACTER_COUNT);
        }
    }
    updateCharacterSprite();
    
    Serial.printf("Theme Switched: BallTheme=%s, Color=0x%06X, Character=%s\n", 
                  BALL_THEMES[currentBallThemeIndex].name, currentBgColor, CHARACTER_REGISTRY[currentCharacterIndex].name);
}

static uint32_t fpsLastMs = 0;
static int      fpsCount = 0, fpsDisplay = 0;

static const std::vector<int> C_MAJOR_SCALE = {60, 62, 64, 65, 67, 69, 71};

// ─────────────────────────────────────────────────────────────
//  电量显示 HUD (按 BtnB 触发，3秒后自动消失，重力自适应方位与旋转，超强滤波防抖)
// ─────────────────────────────────────────────────────────────
static M5Canvas battSprite(&hardware::display());
static uint32_t batteryShowUntilMs = 0;
static float    filteredBatteryPercent = -1.0f;
static int      lockedDisplayBattLevel = -1; // 触发本次显示时锁定的数值
static bool     lockedIsCharging = false;    // 触发本次显示时锁定的充电状态 (彻底防闪烁)
static float    lockedRotAngle = 0.0f;       // 触发本次显示时锁定的旋转角度
static int      lockedCx = 0, lockedCy = 0;  // 触发本次显示时锁定的中心位置
static uint32_t lastBattSampleMs = 0;

static void updateBatteryFilter() {
    if (!hardware::power::available()) return;
    uint32_t now = millis();
    if (now - lastBattSampleMs < 500 && filteredBatteryPercent >= 0.0f) return;
    lastBattSampleMs = now;

    int rawLevel = hardware::power::getBatteryLevel();
    if (rawLevel < 0) rawLevel = 0;
    if (rawLevel > 100) rawLevel = 100;

    if (filteredBatteryPercent < 0.0f) {
        filteredBatteryPercent = (float)rawLevel;
    } else {
        // 重度低通平滑滤波 (0.95 历史权重 + 0.05 新样本)，彻底抹平短时电压纹波与波动
        filteredBatteryPercent = filteredBatteryPercent * 0.95f + (float)rawLevel * 0.05f;
    }
}

static void triggerBatteryDisplay() {
    if (!hardware::power::available()) return;
    updateBatteryFilter();
    
    // 1. 锁定电量数值
    if (filteredBatteryPercent < 0.0f) {
        int raw = hardware::power::getBatteryLevel();
        if (raw < 0) raw = 0; if (raw > 100) raw = 100;
        filteredBatteryPercent = (float)raw;
    }
    lockedDisplayBattLevel = (int)(filteredBatteryPercent + 0.5f);
    if (lockedDisplayBattLevel < 0) lockedDisplayBattLevel = 0;
    if (lockedDisplayBattLevel > 100) lockedDisplayBattLevel = 100;

    // 2. 锁定充电状态 (解决充电检测高频跳变导致字符+号抖动闪烁的问题)
    lockedIsCharging = hardware::power::isCharging();

    // 3. 锁定方位与旋转角度
    int screenW = (currentMode == MODE_FLIP) ? 240 : 135;
    int screenH = (currentMode == MODE_FLIP) ? 135 : 240;
    
    float ax = 0.0f, ay = 0.0f, az = 0.0f;
    if (hardware::imu::isEnabled()) {
        hardware::imu::getAccel(&ax, &ay, &az);
    }
    float cgx, cgy;
    if (screenW > screenH) {
        cgx = -ax; cgy = ay;
    } else {
        cgx = -ay; cgy = -ax;
    }

    if (fabsf(cgx) > fabsf(cgy)) {
        if (cgx < 0.0f) {
            lockedRotAngle = 90.0f;
            lockedCx = screenW - 13;
            lockedCy = screenH - 28;
        } else {
            lockedRotAngle = 270.0f;
            lockedCx = 13;
            lockedCy = 28;
        }
    } else {
        if (cgy < 0.0f) {
            lockedRotAngle = 180.0f;
            lockedCx = 28;
            lockedCy = screenH - 13;
        } else {
            lockedRotAngle = 0.0f;
            lockedCx = screenW - 28;
            lockedCy = 13;
        }
    }

    batteryShowUntilMs = millis() + 3000;
}

static void drawBatteryStatus(M5Canvas* cv) {
    if (millis() >= batteryShowUntilMs) return;

    int battLevel = lockedDisplayBattLevel;
    if (battLevel < 0) battLevel = 0;
    if (battLevel > 100) battLevel = 100;
    bool isCharging = lockedIsCharging;

    // ─────────────────────────────────────────────────────────────
    //  晶莹气泡胶囊 HUD (Glass Bubble Pill - 极客潮玩圆润风格)
    // ─────────────────────────────────────────────────────────────
    const int bw = 48;
    const int bh = 18;
    if (battSprite.width() != bw || battSprite.height() != bh) {
        battSprite.deleteSprite();
        battSprite.createSprite(bw, bh);
        battSprite.setPivot(bw / 2, bh / 2);
    }
    battSprite.fillSprite(0x0000); // 纯黑透明底色

    // 1. 深色极润圆角胶囊底衬 (0x121824) + 微光圆润外框 (0x3E4E68)
    uint16_t capsuleBg = rgb32to16(0x121824);
    uint16_t borderCol = rgb32to16(0x3E4E68);
    battSprite.fillRoundRect(0, 0, bw, bh, 9, capsuleBg);
    battSprite.drawRoundRect(0, 0, bw, bh, 9, borderCol);
    
    // 2. 左侧晶莹指示光珠 (带高光点，与小黄鸭海洋球质感呼应)
    uint16_t orbColor;
    if (isCharging) {
        orbColor = rgb32to16(0x00F0FF); // 极客电光青
    } else if (battLevel > 50) {
        orbColor = rgb32to16(0x2ED573); // 生机晶莹绿
    } else if (battLevel >= 20) {
        orbColor = rgb32to16(0xFFA502); // 暖阳琥珀橙
    } else {
        orbColor = rgb32to16(0xFF4757); // 警示珊瑚红
    }
    int dotX = 10;
    int dotY = 9;
    battSprite.fillCircle(dotX, dotY, 4, rgb32to16(0x080E18)); // 外层光圈
    battSprite.fillCircle(dotX, dotY, 3, orbColor);            // 晶莹核心
    battSprite.drawPixel(dotX - 1, dotY - 1, TFT_WHITE);       // 晶体顶高光

    // 3. 右侧纯净高对比度文字 (无重影阴影，锐利清晰)
    battSprite.setTextDatum(textdatum_t::middle_left);
    battSprite.setTextSize(1);
    char buf[12];
    snprintf(buf, sizeof(buf), "%d%%", battLevel);
    
    // 纯白高亮文字，绝无偏移重影
    battSprite.setTextColor(TFT_WHITE);
    battSprite.drawString(buf, 17, 9);

    // 将晶莹气泡胶囊旋转推送到主画布
    battSprite.pushRotateZoom(cv, lockedCx, lockedCy, lockedRotAngle, 1.0f, 1.0f, 0x0000);
}


// ─────────────────────────────────────────────────────────────
//  音效生成逻辑
// ─────────────────────────────────────────────────────────────
static void playKeyTone() {
    if (!hardware::audio::available() || SYSTEM_VOLUME == 0)
    return;
    int midi = C_MAJOR_SCALE[random(C_MAJOR_SCALE.size())] + 12; 
    double freq = 440.0 * pow(2.0, (midi - 69) / 12.0);
    float durationSec = 0.04f; 
    int sampleRate = 44100;
    int sampleCount = (int)(sampleRate * durationSec);
    std::vector<int16_t> buffer(sampleCount * 2);
    float amplitude = 32767.0f * 0.85f; 
    for (int i = 0; i < sampleCount; i++) {
        float amp = amplitude;
        if (i > sampleCount - 200) amp *= (float)(sampleCount - i) / 200.0f;
        int16_t val = (int16_t)(amp * sin(2.0 * M_PI * freq * i / sampleRate));
        buffer[i * 2] = val; buffer[i * 2 + 1] = val;
    }
    hardware::audio::playRaw(buffer.data(), buffer.size(), sampleRate, true, 1, 0);
}

static void playCollisionSound(float energy) {
    if (!hardware::audio::available() || SYSTEM_VOLUME == 0)
    return;
    // 根据能量动态决定频率 (1200Hz ~ 2200Hz)
    float ratio = fminf(1.0f, sqrtf(energy) / sqrtf(VIBR_ENERGY_LIMIT));
    double freq = 1200.0 + (ratio * 1000.0);
    float durationSec = 0.015f; 
    int sampleRate = 44100;
    int sampleCount = (int)(sampleRate * durationSec);
    
    static int16_t colBuffer[800 * 2]; // 静态缓冲区减少分配开销
    int realCount = min(sampleCount, 800);
    float amplitude = 32767.0f * (0.3f + ratio * 0.5f); // 撞得越重越响
    
    for (int i = 0; i < realCount; i++) {
        // 极快的线性衰减包络
        float env = (float)(realCount - i) / realCount;
        int16_t val = (int16_t)(amplitude * env * sin(2.0 * M_PI * freq * i / sampleRate));
        colBuffer[i * 2] = val; colBuffer[i * 2 + 1] = val;
    }
    // 播放到通道 1
    hardware::audio::playRaw(colBuffer, realCount * 2, sampleRate, true, 1, 1);
}

// ─────────────────────────────────────────────────────────────
//  物理核心
// ─────────────────────────────────────────────────────────────
inline float distSq(float dx, float dy) { return dx * dx + dy * dy; }




static void physicsStepBOTTLE(float dt) {
    if (!bottleFluid || !bottleGrid) return;

#ifdef LIQUIDDUCK_WAVESHARE
    // Reuse the validated planar gravity mapping and low-pass filter.
    // The Bottle solver applies its own gravity scale to acceleration in g.
    const float gx = waveshare::bottle::gravityInG(imuGX, GRAVITY_STRENGTH);
    const float gy = waveshare::bottle::gravityInG(imuGY, GRAVITY_STRENGTH);
    flip_step(bottleFluid, dt, gx, gy);
    if (currentMode == MODE_BOTTLE)
    {
        flip_get_led_grid(bottleFluid, bottleGrid, currentFluidW, currentFluidH);
    }
#else
    float ax, ay, az;
    hardware::imu::getAccel(&ax, &ay, &az);
    float gx = -ay;
    float gy = -ax;
    if (fabsf(gx) < IMU_DEADZONE) gx = 0;
    if (fabsf(gy) < IMU_DEADZONE) gy = 0;

    float sub_dt = dt * 0.5f;
    flip_step(bottleFluid, sub_dt, gx, gy);
    flip_step(bottleFluid, sub_dt, gx, gy);
    flip_get_led_grid(bottleFluid, bottleGrid, currentFluidW, currentFluidH);
    
    float accelMag = sqrtf(ax*ax + ay*ay + az*az);
    float currentShake = fabsf(accelMag - 1.0f);
    if (currentShake > 0.5f) {
        frameEnergy = fmaxf(frameEnergy, currentShake * 100.0f);
    }
#endif
}

static void renderFrameBOTTLE() {
    if (!bottleFluid || !bottleGrid) return;
    uint32_t bg32 = (currentMode == MODE_BOTTLE) ? OCEAN_PALETTE[0] : PIXEL_PALETTES[currentPixelPaletteIndex][0];
    canvas.fillSprite(rgb32to16(bg32));
#ifdef LIQUIDDUCK_WAVESHARE
    const float cellW = (float)canvas.width() / currentFluidW;
    const float cellH = (float)canvas.height() / currentFluidH;
#else
    float cellW = 135.0f / currentFluidW;
    float cellH = 240.0f / currentFluidH;
#endif

    if (currentMode == MODE_SOLID_PIXEL || currentMode == MODE_GRADIENT_PIXEL) {
        // ================= 赛博像素流体模式 (无分摊、孤立粒子点电荷累加引擎) =================
        // 专门开辟一块临时点密度网格，将每个粒子当成完美的“单格点”，彻底打破双线性插值带来的 4 格马赛克效应！
#ifdef LIQUIDDUCK_WAVESHARE
        // Reuse the allocated grid instead of allocating/freeing every frame.
        float* tempGrid = bottleGrid;
        waveshare::bottle::accumulatePixelGrid(bottleFluid, tempGrid, currentFluidW);
        if (tempGrid) {
#else
        float* tempGrid = (float*)malloc(sizeof(float) * currentFluidW * currentFluidH);
        if (tempGrid) {
            memset(tempGrid, 0, sizeof(float) * currentFluidW * currentFluidH);
            
            int num = 0; float *pos = nullptr; float *vel = nullptr;
            flip_get_particles(bottleFluid, &num, &pos, &vel);
            
            if (num > 0 && pos) {
                for (int i = 0; i < num; i++) {
                    int gx = (int)(pos[2*i+0] * currentFluidW);
                    int gy = (int)(pos[2*i+1] * currentFluidW);
                    if (gx < 0) gx = 0; if (gx >= currentFluidW) gx = currentFluidW - 1;
                    if (gy < 0) gy = 0; if (gy >= currentFluidH) gy = currentFluidH - 1;
                    
                    tempGrid[gx * currentFluidH + gy] += 1.0f; // 100% 力量加给它当前所在的唯一单格子
                }
            }
#endif

            for (int x = 0; x < currentFluidW; x++) {
                for (int y = 0; y < currentFluidH; y++) {
                    float density = tempGrid[x * currentFluidH + y];
                    if (density > 0.0f) {
                        uint32_t color32;
                        if (currentMode == MODE_SOLID_PIXEL) {
                            color32 = getPixelSolidColor(density);
                        } else {
                            color32 = getPixelGradientColor(density);
                        }
                        uint16_t color16 = rgb32to16(color32);
                        
                        float rx = x * cellW + 1.0f;
                        float ry = y * cellH + 1.0f;
                        float rw = cellW - 2.0f;
                        float rh = cellH - 2.0f;
                        canvas.fillRoundRect(lrintf(rx), lrintf(ry), (int)ceilf(rw), (int)ceilf(rh), 2, color16);
                    }
                }
            }
#ifndef LIQUIDDUCK_WAVESHARE
            free(tempGrid);
#endif
        }
    } else {
        // ================= 原生柔连海洋瓶模式 (采用双线性插值平滑渐变波浪) =================
        for (int x = 0; x < currentFluidW; x++) {
            for (int y = 0; y < currentFluidH; y++) {
                float density = bottleGrid[x * currentFluidH + y];
                if (density > 0.1f) {
                    uint32_t color32 = getFluidColor(density);
                    uint16_t color16 = rgb32to16(color32);
#ifdef LIQUIDDUCK_WAVESHARE
                    // At 32 x 32, cells alternate between 7 and 8 pixels.
                    const int left = waveshare::bottle::cellEdge(x, canvas.width(), currentFluidW);
                    const int right = waveshare::bottle::cellEdge(x + 1, canvas.width(), currentFluidW);
                    const int top = waveshare::bottle::cellEdge(y, canvas.height(), currentFluidH);
                    const int bottom = waveshare::bottle::cellEdge(y + 1, canvas.height(), currentFluidH);
                    canvas.fillRect(left, top, right - left, bottom - top, color16);
#else
                    canvas.fillRect(lrintf(x * cellW), lrintf(y * cellH), (int)ceilf(cellW), (int)ceilf(cellH), color16);
#endif
                }
            }
        }
    }
    drawBatteryStatus(&canvas);
    canvas.pushSprite(
    (hardware::display().width() - canvas.width()) / 2,
    (hardware::display().height() - canvas.height()) / 2
);
}

static void triggerExplosionFLIP() {
    if (!fluid) return;
    int num; float *pos, *vel;
    flip_get_particles(fluid, &num, &pos, &vel);
    if (num <= 0) return;
    int target = random(num);
    float ex = pos[2*target+0]; float ey = pos[2*target+1];
    float rSq = EXPLOSION_RADIUS * EXPLOSION_RADIUS;
    for (int i = 0; i < num; i++) {
        float dx = pos[2*i+0] - ex; float dy = pos[2*i+1] - ey;
        float d2 = dx*dx + dy*dy;
        if (d2 < rSq && d2 > 0.01f) {
            float d = sqrtf(d2); float f = (EXPLOSION_RADIUS - d) / EXPLOSION_RADIUS * EXPLOSION_FORCE;
            vel[2*i+0] += (dx/d)*f; vel[2*i+1] += (dy/d)*f;
        }
    }
    duck.vx += (duck.x - ex) * 2.0f; duck.vy += (duck.y - ey) * 2.0f; 
    duck.aVel += (random(60) - 30); // 爆炸时给一个随机角速度
    playKeyTone();
}

#ifdef LIQUIDDUCK_WAVESHARE

// Apply a local radial impulse at the actual touchscreen coordinates.
static void triggerTouchSplashFLIP(float screenX, float screenY)
{
    if (!fluid || flip_scale_x <= 0.0f || flip_scale_y <= 0.0f)
    {
        return;
    }

    int num = 0;
    float* pos = nullptr;
    float* vel = nullptr;

    flip_get_particles(fluid, &num, &pos, &vel);

    if (num <= 0 || !pos || !vel)
    {
        return;
    }

    const float ex = screen_to_sim_x(screenX);
    const float ey = screen_to_sim_y(screenY);

    // Measure the interaction radius in screen pixels.
    constexpr float TOUCH_RADIUS_PX = 60.0f;
    constexpr float TOUCH_FORCE = EXPLOSION_FORCE * 0.65f;
    const float radiusSq = TOUCH_RADIUS_PX * TOUCH_RADIUS_PX;

    int affected = 0;

    for (int i = 0; i < num; i++)
    {
        const float dx = pos[2*i] - ex;
        const float dy = pos[2*i+1] - ey;

        const float px = dx * flip_scale_x;
        const float py = dy * flip_scale_y;
        const float pixelDistanceSq = px*px + py*py;
        const float simDistanceSq = dx*dx + dy*dy;

        if (!(pixelDistanceSq < radiusSq &&
              simDistanceSq > 0.01f))
        {
            continue;
        }

        const float d = sqrtf(simDistanceSq);
        const float falloff =
            1.0f - sqrtf(pixelDistanceSq) / TOUCH_RADIUS_PX;
        const float impulse = TOUCH_FORCE * falloff;

        vel[2*i]   += (dx / d) * impulse;
        vel[2*i+1] += (dy / d) * impulse;

        affected++;
    }

    Serial.printf("LOCAL SPLASH | X: %.0f | Y: %.0f | Particles: %d\n",
                  screenX, screenY, affected);
}

// Apply a bounded directional impulse near the swept finger path.
static void triggerTouchDragFLIP(const hardware::touch::DragSample& drag)
{
    if (!fluid || flip_scale_x <= 0.0f || flip_scale_y <= 0.0f)
    {
        return;
    }

    const float startX = drag.fromX;
    const float startY = drag.fromY;
    const float dx = static_cast<float>(drag.toX) - startX;
    const float dy = static_cast<float>(drag.toY) - startY;
    const float travelSq = dx*dx + dy*dy;

    if (travelSq < 1.0f)
    {
        return;
    }

    constexpr float DRAG_RADIUS_PX = 36.0f;
    constexpr float MAX_FINGER_SPEED = 700.0f;
    constexpr float MAX_IMPULSE = 180.0f;
    constexpr float DRAG_COUPLING = 0.45f;

    // Convert pixel movement to a target velocity in simulation units/sec.
    const float elapsed = fmaxf(drag.elapsedMs * 0.001f, 0.016f);

    float targetVX = dx / (flip_scale_x * elapsed);
    float targetVY = dy / (flip_scale_y * elapsed);
    const float speedSq = targetVX*targetVX + targetVY*targetVY;

    if (speedSq > MAX_FINGER_SPEED * MAX_FINGER_SPEED)
    {
        const float scale = MAX_FINGER_SPEED / sqrtf(speedSq);
        targetVX *= scale;
        targetVY *= scale;
    }

    int num = 0;
    float* pos = nullptr;
    float* vel = nullptr;

    flip_get_particles(fluid, &num, &pos, &vel);

    if (num <= 0 || !pos || !vel)
    {
        return;
    }

    int affected = 0;
    const float radiusSq = DRAG_RADIUS_PX * DRAG_RADIUS_PX;

    for (int i = 0; i < num; i++)
    {
        // Find the closest point along the finger's movement segment.
        const float px = sim_to_screen_x(pos[2*i]) - startX;
        const float py = sim_to_screen_y(pos[2*i+1]) - startY;
        const float t = fminf(1.0f,
                        fmaxf(0.0f, (px*dx + py*dy) / travelSq));

        const float offsetX = px - t*dx;
        const float offsetY = py - t*dy;
        const float distanceSq = offsetX*offsetX + offsetY*offsetY;

        if (!(distanceSq < radiusSq))
        {
            continue;
        }

        // Blend particle velocity toward the finger velocity.
        const float weight =
            1.0f - sqrtf(distanceSq) / DRAG_RADIUS_PX;
        const float coupling = weight * DRAG_COUPLING;

        float impulseX = (targetVX - vel[2*i]) * coupling;
        float impulseY = (targetVY - vel[2*i+1]) * coupling;
        const float impulseSq = impulseX*impulseX + impulseY*impulseY;

        if (impulseSq > MAX_IMPULSE * MAX_IMPULSE)
        {
            const float scale = MAX_IMPULSE / sqrtf(impulseSq);
            impulseX *= scale;
            impulseY *= scale;
        }

        // Do not change particle positions or bypass tank collisions.
        vel[2*i] += impulseX;
        vel[2*i+1] += impulseY;
        affected++;
    }

    // Rate-limit diagnostics to reduce serial overhead.
    static uint32_t lastReport = 0;
    const uint32_t now = millis();

    if (now - lastReport >= 250)
    {
        lastReport = now;
        Serial.printf("TOUCH DRAG | dx: %.0f | dy: %.0f | Particles: %d\n",
                      dx, dy, affected);
    }
}

static void triggerTouchSplashGrid(uint16_t x, uint16_t y)
{
    const int affected = waveshare::bottle::splash(bottleFluid, x, y, SCREEN_W, currentFluidW);
    Serial.printf("%s SPLASH | X: %u | Y: %u | Particles: %d\n",
                  currentMode == MODE_BOTTLE ? "BOTTLE" : "PIXEL",
                  (unsigned)x, (unsigned)y, affected);
}

static void triggerTouchDragGrid(const hardware::touch::DragSample& drag)
{
    const int dx = (int)drag.toX - (int)drag.fromX;
    const int dy = (int)drag.toY - (int)drag.fromY;
    if (dx == 0 && dy == 0) return;

    const int affected = waveshare::bottle::drag(bottleFluid,
        drag.fromX, drag.fromY, drag.toX, drag.toY, drag.elapsedMs, SCREEN_W, currentFluidW);

    static uint32_t lastReport = 0;
    const uint32_t now = millis();
    if (now - lastReport >= 250)
    {
        lastReport = now;
        Serial.printf("%s DRAG | dx: %d | dy: %d | Particles: %d\n",
                      currentMode == MODE_BOTTLE ? "BOTTLE" : "PIXEL",
                      dx, dy, affected);
    }
}

#endif

static void renderFrameFLIP() {
    canvas.fillSprite(rgb32to16(currentBgColor));
    drawClouds(&canvas); // 恢复海洋球模式下的云朵
    const float glintIdxSq = SPEED_GLINT_THRESHOLD * SPEED_GLINT_THRESHOLD;
    
    if (fluid) {
        int num; float *pos, *vel;
        flip_get_particles(fluid, &num, &pos, &vel);
        if (num <= 0 || !pos || !vel) return;
        float pRadius = flip_get_particle_radius(fluid);

        for (int i = 0; i < num; i++) {
            float vx = vel[2*i+0], vy = vel[2*i+1];
            float v2 = vx*vx + vy*vy;
            uint8_t cIdx = (i < particleColors.size()) ? particleColors[i] : 0;
            float px = sim_to_screen_x(pos[2*i+0]);
            float py = sim_to_screen_y(pos[2*i+1]);
            ballSprites[(v2 > glintIdxSq) ? 1 : 0][cIdx].pushSprite(&canvas, (int)(px - pRadius), (int)(py - pRadius), 0x0001);
        }
    }
    // 渲染旋转的鸭子 (使用 pushRotateZoom，以 x,y 为旋转中心)
    float dx = sim_to_screen_x(duck.x);
    float dy = sim_to_screen_y(duck.y);
    duckSprite.pushRotateZoom(&canvas, dx, dy, duck.angle, 1.0f, 1.0f, 0x0001);
    
    drawBatteryStatus(&canvas);
    canvas.pushSprite(
    (hardware::display().width() - canvas.width()) / 2,
    (hardware::display().height() - canvas.height()) / 2
);
}

extern float flip_boundary_energy;

static void physicsStepFLIP(float dt) {
    if (!fluid) return;

    flip_step(fluid, dt, imuGX, imuGY);

    if (flip_boundary_energy > VIBR_V_THRESHOLD) {
        frameEnergy = fmaxf(frameEnergy, flip_boundary_energy * flip_boundary_energy * VIBR_BOUNDARY_W);
    }
    flip_boundary_energy = 0.0f;

    int num; float *pos, *vel;
    flip_get_particles(fluid, &num, &pos, &vel);
    if (num <= 0 || !pos || !vel) return;

    // 晶莹流体专属动力学微调已移除

    duck.vx += imuGX * DUCK_GRAVITY_SCALE * dt;
    duck.vy += imuGY * DUCK_GRAVITY_SCALE * dt;
    duck.lastX = duck.x; duck.lastY = duck.y;
    duck.x += duck.vx * dt; duck.y += duck.vy * dt;
    float pRadius = flip_get_particle_radius(fluid);

    const float charRadius = CHARACTER_REGISTRY[currentCharacterIndex].radius;
    const float duckMinDist = charRadius + pRadius;
    const float duckMinDistSq = duckMinDist * duckMinDist;
    
    for (int i = 0; i < num; i++) {
        float dx = pos[2*i+0] - duck.x, dy = pos[2*i+1] - duck.y;
        float d2 = distSq(dx, dy);
        if (d2 < duckMinDistSq) {
            float d = sqrtf(d2); if (d < 0.01f) d = 0.1f;
            float overlap = (duckMinDist - d);
            float nx = dx / d, ny = dy / d;
            pos[2*i+0] += nx * overlap * 0.95f;
            pos[2*i+1] += ny * overlap * 0.95f;
            
            // ✨ 核心注入：当鸭子排斥海洋球时，附加一个弹射速度，彻底激活“撞击溅射感”！
            vel[2*i+0] += nx * overlap * 25.0f;
            vel[2*i+1] += ny * overlap * 25.0f;
            
            duck.x -= nx * overlap * 0.05f;
            duck.y -= ny * overlap * 0.05f;
            if (overlap > 0.1f) {
                frameEnergy += overlap * overlap * VIBR_PARTICLE_W;
            }
        }
    }

    // 鸭子的物理边界必须和 FLIP 流体的物理边界保持一致，否则会“卡”在流体底部的 padding 中无法上浮。
    // 在 FLIP 中，流体被限制在距离边缘 h (也就是 pRadius / 0.35) 的范围内。
    float duckMinX = flip_h + charRadius;
    float duckMaxX = flip_tank_w - charRadius;
    float duckMinY = flip_h + charRadius;
    float duckMaxY = flip_tank_h - charRadius;

    if (duck.x < duckMinX) { duck.x = duckMinX; duck.vx *= -0.5f; }
    else if (duck.x > duckMaxX) { duck.x = duckMaxX; duck.vx *= -0.5f; }
    if (duck.y < duckMinY) { duck.y = duckMinY; duck.vy *= -0.5f; }
    else if (duck.y > duckMaxY) { duck.y = duckMaxY; duck.vy *= -0.5f; }
    


    float invDt = 1.0f / dt;
    float dnvx = (duck.x - duck.lastX) * invDt;
    float dnvy = (duck.y - duck.lastY) * invDt;
    duck.vx = dnvx * 0.98f; 
    duck.vy = dnvy * 0.98f;

#ifdef LIQUIDDUCK_WAVESHARE
    // The sprite's rotated bounding radius can exceed its collision radius.
    const auto& asset = CHARACTER_REGISTRY[currentCharacterIndex];
    const float w = (float)asset.width;
    const float h = (float)asset.height;
    const float visualRadius = 0.5f * sqrtf(w*w + h*h) / flip_scale_x;
    const float objectRadius = fmaxf(charRadius, visualRadius);
    const float tankRadius = (SCREEN_W * 0.5f - 2.0f) / flip_scale_x;
    constrain_to_circle(duck.x, duck.y, duck.vx, duck.vy,
        screen_to_sim_x(SCREEN_W * 0.5f),
        screen_to_sim_y(SCREEN_H * 0.5f),
        tankRadius - objectRadius, 0.5f);

    // The duck collision loop may have displaced particles after flip_step().
    flip_constrain_circle(fluid);
#endif
}

// ─────────────────────────────────────────────────────────────
//  震动引擎
// ─────────────────────────────────────────────────────────────
static void initVibrator()
{
    hardware::vibration::begin(
        VIBR_PIN,
        VIBR_PWM_CHANNEL,
        VIBR_PWM_FREQ,
        VIBR_PWM_BITS
    );
}

static void updateVibrator() {
        if (!hardware::vibration::available())
    {
        frameEnergy = 0.0f;
        vibrLevel = 0.0f;
        return;
    }
    static uint32_t lastVibrMs = 0;
    uint32_t now = millis();
    if (now - lastVibrMs < VIBR_UPDATE_MS) return;
    lastVibrMs = now;

    float target = 0.0f;
    float currentImpact = 0.0f;
    if (frameEnergy > 0.0f) {
        // 应用单帧能量上限，防止大量粒子堆叠导致震动过载
        currentImpact = fminf(frameEnergy, VIBR_ENERGY_LIMIT);
        float limitedEnergy = currentImpact; // 保持对后续计算的兼容
        
        // 非线性映射：sqrt 压缩
        target = sqrtf(limitedEnergy) * VIBR_ENERGY_SCALE;
        target = fminf(target, VIBR_MAX);
        // 低通滤波平滑
        vibrLevel = vibrLevel * (1.0f - VIBR_LPF_ALPHA) + target * VIBR_LPF_ALPHA;
    } else {
        // 无碰撞时冷却衰减
        vibrLevel *= VIBR_DECAY;
    }

    // 阈值过滤 + 最小启动 PWM：确保电机能开始转动
    uint8_t pwmOut = 0;
    if (vibrLevel > VIBR_THRESHOLD) {
        pwmOut = (uint8_t)fminf(fmaxf(vibrLevel, VIBR_MIN_PWM), VIBR_MAX);
        // [新增] 只有在这一帧确实有物理碰撞时才触发音效
        if (currentImpact > 0) playCollisionSound(currentImpact);
    }
    hardware::vibration::write(
    VIBR_PWM_CHANNEL,
    pwmOut
);

    frameEnergy = 0.0f; // 采集完成，清零等待下一帧
}

static void initParticlesFLIP() {
    if (fluid) flip_destroy(fluid);
    float fillRatio = FLUID_FILL_RATIO;
    fluid = flip_create(SCREEN_W, SCREEN_H, FLIP_GRID_W, FLIP_GRID_H, fillRatio);
#ifdef LIQUIDDUCK_WAVESHARE
    if (!fluid)
    {
        // Leave the currently active Bottle simulation untouched on failure.
        return;
    }
#endif
    if (fluid) {
        flip_set_gravity_scale(fluid, 1.0f);
        flip_set_solver_quality(fluid, FLIP_PUSH_ITERS, FLIP_PRESSURE_ITERS, FLIP_RATIO);
        
        int num;
        flip_get_particles(fluid, &num, nullptr, nullptr);
        if (num < 0) num = 0;
        if (num > 500) num = 500;
        particleColors.resize(num);
        for(int i=0; i<num; i++) {
            particleColors[i] = (uint8_t)random(8);
        }
    }
    
    int sim_num_x_d = FLIP_GRID_W + 2;
    int sim_num_y_d = FLIP_GRID_H + 2;
    float hx_d = (float)SCREEN_W / (sim_num_x_d - 1);
    float hy_d = (float)SCREEN_H / (sim_num_y_d - 1);
    flip_h = fminf(hx_d, hy_d);
    flip_tank_w = flip_h * (sim_num_x_d - 1);
    flip_tank_h = flip_h * (sim_num_y_d - 1);
    flip_scale_x = (float)SCREEN_W / (flip_tank_w - flip_h);
    flip_scale_y = (float)SCREEN_H / (flip_tank_h - flip_h);

#ifdef LIQUIDDUCK_WAVESHARE
    // Convert the visible screen circle into simulation coordinates.
    flip_set_circle(fluid,
        screen_to_sim_x(SCREEN_W * 0.5f),
        screen_to_sim_y(SCREEN_H * 0.5f),
        (SCREEN_W * 0.5f - 2.0f) / flip_scale_x);
    int kept = 0;
    flip_get_particles(fluid, &kept, nullptr, nullptr);
    particleColors.resize(kept > 500 ? 500 : kept);
    Serial.printf("Circular tank: %d particles\n", kept);
#endif

    float startRadius = CHARACTER_REGISTRY[0].radius;
    duck.x = duck.lastX = screen_to_sim_x(SCREEN_W / 2.0f); 
    duck.y = duck.lastY = screen_to_sim_y(startRadius + 5.0f); 
    duck.vx = duck.vy = 0.0f; duck.angle = duck.aVel = 0.0f;
}

#ifdef LIQUIDDUCK_WAVESHARE
static const char* waveshareModeName(PhysicsMode mode)
{
    switch (mode)
    {
        case MODE_FLIP: return "FLIP";
        case MODE_BOTTLE: return "BOTTLE";
        case MODE_SOLID_PIXEL: return "SOLID PIXEL";
        case MODE_GRADIENT_PIXEL: return "GRADIENT PIXEL";
        default: return "UNKNOWN";
    }
}

#ifndef LIQUIDDUCK_WAVESHARE_BOTTLE_TEST
// Keep the active solver until the replacement is successfully created.
// Both modes share the existing 240 x 240 canvas and display orientation.
static bool switchWaveshareMode()
{
    const PhysicsMode previous = currentMode;
    PhysicsMode next = MODE_FLIP;

    // Original LiquidDuck mode order.
    switch (previous)
    {
        case MODE_FLIP: next = MODE_SOLID_PIXEL; break;
        case MODE_SOLID_PIXEL: next = MODE_GRADIENT_PIXEL; break;
        case MODE_GRADIENT_PIXEL: next = MODE_BOTTLE; break;
        case MODE_BOTTLE: next = MODE_FLIP; break;
        default: return false;
    }

    if (next == MODE_FLIP)
    {
        initParticlesFLIP();
        if (!fluid)
        {
            Serial.println("MODE SWITCH FAILED | BOTTLE remains active");
            return false;
        }

        destroyBottleSimulation();
        initClouds();
        // FLIP sprites and the selected theme/character were retained.
    }
    else if (previous == MODE_SOLID_PIXEL && next == MODE_GRADIENT_PIXEL)
    {
        // Only the renderer changes, so preserve fluid, palette and grid.
        if (!bottleFluid || !bottleGrid) return false;
    }
    else
    {
        if (!initFluidForMode(next))
        {
            Serial.printf("MODE SWITCH FAILED | %s remains active\n",
                          waveshareModeName(previous));
            return false;
        }

        // Release the old FLIP solver only after the new grid solver exists.
        if (fluid)
        {
            flip_destroy(fluid);
            fluid = nullptr;
        }
    }

    currentMode = next;

    frameEnergy = 0.0f;
    vibrLevel = 0.0f;
    flip_boundary_energy = 0.0f;
    fpsCount = fpsDisplay = 0;
    fpsLastMs = millis();

    Serial.printf("MODE SWITCH | %s -> %s | Canvas: %d x %d | Heap: %lu | PSRAM: %lu\n",
                  waveshareModeName(previous), waveshareModeName(currentMode),
                  canvas.width(), canvas.height(),
                  (unsigned long)ESP.getFreeHeap(),
                  (unsigned long)ESP.getFreePsram());
    return true;
}
#endif
#endif

void setup()
{
#ifdef LIQUIDDUCK_WAVESHARE

    Serial.begin(115200);
    delay(1000);

    Serial.println();
    Serial.println("==============================");
#ifdef LIQUIDDUCK_WAVESHARE_BOTTLE_TEST
    Serial.println("LiquidDuck Waveshare Bottle Test");
#else
    Serial.println("LiquidDuck Waveshare Application");
#endif
    Serial.println("==============================");

    Serial.printf("Initial heap: %lu bytes\n",
        (unsigned long)ESP.getFreeHeap());

    Serial.printf("Initial PSRAM: %lu bytes\n",
        (unsigned long)ESP.getFreePsram());

#endif

    // Initialise hardware.
    hardware::begin();

#ifdef LIQUIDDUCK_WAVESHARE
    hardware::display().setRotation(0);
#else
    hardware::display().setRotation(1);
#endif

    hardware::display().setBrightness(SYSTEM_BRIGHTNESS);

#ifdef LIQUIDDUCK_WAVESHARE
    hardware::display().fillScreen(TFT_BLACK);
#endif

    // Initialise audio.
    hardware::audio::begin();
    hardware::audio::setVolume(SYSTEM_VOLUME);

    // Allocate the application framebuffer.
    // Allocate the application framebuffer.

#ifdef LIQUIDDUCK_WAVESHARE

    unsigned long heapBeforeCanvas = ESP.getFreeHeap();
    unsigned long psramBeforeCanvas = ESP.getFreePsram();

    // Prefer internal RAM for faster rendering.
    canvas.setPsram(false);

    Serial.println("Canvas: attempting internal RAM");

#endif

    void* canvasBuffer = canvas.createSprite(
        SCREEN_W,
        SCREEN_H
    );

    #ifdef LIQUIDDUCK_WAVESHARE

        // Fall back to PSRAM if internal allocation fails.
        if (!canvasBuffer && psramFound())
        {
            Serial.println(
                "Canvas: internal allocation failed, trying PSRAM"
            );

            canvas.deleteSprite();
            canvas.setPsram(true);

            canvasBuffer = canvas.createSprite(
                SCREEN_W,
                SCREEN_H
            );
        }

    #endif

        if (!canvasBuffer)
        {
            Serial.println("FAIL: Canvas allocation");

            while (true)
            {
                delay(1000);
            }
        }

    #ifdef LIQUIDDUCK_WAVESHARE

        Serial.printf(
            "Canvas heap consumed: %ld bytes\n",
            (long)heapBeforeCanvas - (long)ESP.getFreeHeap()
        );

        Serial.printf(
            "Canvas PSRAM consumed: %ld bytes\n",
            (long)psramBeforeCanvas - (long)ESP.getFreePsram()
        );

        if (currentMode == MODE_FLIP)
        {
            Serial.printf(
                "Pressure iterations: %d\n",
                FLIP_PRESSURE_ITERS
            );
        }

    #endif
    Serial.printf(
        "PASS: Canvas allocated: %d x %d\n",
        canvas.width(),
        canvas.height()
    );

    // Initialise motion sensor.
    bool imuReady = hardware::imu::init();

    Serial.println(
        imuReady ?
        "PASS: IMU initialised" :
        "WARNING: IMU initialisation failed"
    );

    randomSeed(micros());

    // Initialise character graphics.
    updateCharacterSprite();

    Serial.printf(
        "Character Count: %d\n",
        CHARACTER_COUNT
    );

    // Initialise simulation.
    initClouds();

    if (currentMode == MODE_FLIP)
    {
        initParticlesFLIP();

        if (!fluid)
        {
            Serial.println("FAIL: FLIP initialisation");

            while (true)
            {
                delay(1000);
            }
        }

        Serial.println("PASS: FLIP initialised");
    }
    else
    {
        initFluidForMode(currentMode);
#ifdef LIQUIDDUCK_WAVESHARE
        if (!bottleFluid || !bottleGrid)
        {
            Serial.println("FAIL: Bottle initialisation");
            while (true)
            {
                delay(1000);
            }
        }
        Serial.println("PASS: Bottle initialised");
#endif
    }

    // Initialise particle graphics.
    updateBallSprites(currentBallThemeIndex);

    currentBgColor =
        BALL_THEMES[currentBallThemeIndex].defaultBg;

    initVibrator();
    updateBatteryFilter();

    fpsLastMs = millis();

#ifdef LIQUIDDUCK_WAVESHARE

    Serial.printf("Free heap: %lu bytes\n",
        (unsigned long)ESP.getFreeHeap());

    Serial.printf("Free PSRAM: %lu bytes\n",
        (unsigned long)ESP.getFreePsram());

    hardware::input::begin();
    Serial.println("SETUP COMPLETE");
    Serial.println("==============================");

#endif
}

void loop() {
    hardware::input::update(); // 统一使用 M5Unified 的更新逻辑
#ifdef LIQUIDDUCK_WAVESHARE
    bool allowTouch = true;
#ifndef LIQUIDDUCK_WAVESHARE_BOTTLE_TEST
    // Consume the rest of the mode-switching contact. Holding or moving
    // the same finger must not operate the newly selected simulation.
    static bool suppressTouchUntilRelease = false;
    // A fresh press also recovers if the preceding release was missed.
    if (!hardware::touch::isPressed() || hardware::touch::wasPressed())
    {
        suppressTouchUntilRelease = false;
    }
    if (!suppressTouchUntilRelease && hardware::touch::wasLongPressed())
    {
        switchWaveshareMode();
        suppressTouchUntilRelease = true;
    }
    allowTouch = !suppressTouchUntilRelease;
#endif
#endif

    updateBatteryFilter(); // 持续平稳后台滤波
    static bool lastKbdPressed = false;

    
    // 兼容判定：Cardputer 键盘按下 OR 任何设备的 BtnA (StickS3 正面按键) 按下
    bool currentKbdPressed = hardware::input::keyboardPressed();
    bool btnAPressed = hardware::input::buttonAPressed();
#ifdef LIQUIDDUCK_WAVESHARE
    btnAPressed = btnAPressed && allowTouch;
#endif

    if ((currentKbdPressed && !lastKbdPressed) || btnAPressed) {
        switch (currentMode) {
            case MODE_FLIP:
#ifdef LIQUIDDUCK_WAVESHARE
            {
                uint16_t x = 0;
                uint16_t y = 0;
                if (hardware::touch::getPressPosition(x, y))
                {
                    triggerTouchSplashFLIP(x, y);
                }
            }
#else
                triggerExplosionFLIP();
#endif
                break;
#ifdef LIQUIDDUCK_WAVESHARE
            case MODE_BOTTLE:
            case MODE_SOLID_PIXEL:
            case MODE_GRADIENT_PIXEL:
            {
                uint16_t x = 0;
                uint16_t y = 0;
                if (hardware::touch::getPressPosition(x, y))
                {
                    triggerTouchSplashGrid(x, y);
                }
                break;
            }
#endif
            default: break;
        }
    }
    lastKbdPressed = currentKbdPressed;

#ifdef LIQUIDDUCK_WAVESHARE
    if (currentMode == MODE_FLIP && allowTouch)
    {
        hardware::touch::DragSample drag;
        if (hardware::touch::getDragSample(drag))
        {
            triggerTouchDragFLIP(drag);
        }

        if (hardware::touch::wasDoubleTapped())
        {
            switchTheme();
            playKeyTone();
        }
    }
    else if (allowTouch)
    {
        hardware::touch::DragSample drag;
        if (hardware::touch::getDragSample(drag))
        {
            triggerTouchDragGrid(drag);
        }

        if (hardware::touch::wasDoubleTapped())
        {
            // Reuse the original eight pixel/ocean palettes without
            // reallocating the canvas or the current simulation.
            currentPixelPaletteIndex = (currentPixelPaletteIndex + 1) % PIXEL_PALETTE_COUNT;
            Serial.printf("%s PALETTE SWITCH | Index: %d\n",
                          currentMode == MODE_BOTTLE ? "BOTTLE" : "PIXEL",
                          currentPixelPaletteIndex);
        }
    }
#endif

    static uint32_t lastLoopMs = millis();
    uint32_t nowLoop = millis();
    float dt = (nowLoop - lastLoopMs) / 1000.0f;
    #ifdef LIQUIDDUCK_WAVESHARE

        // Allow limited catch-up after a slow frame.
        if (dt > 0.050f) dt = 0.050f;

    #else

        // Preserve original StickS3 behaviour.
        if (dt > 0.033f) dt = 0.033f;

    #endif
    if (dt <= 0.0f) dt = 0.001f;
    lastLoopMs = nowLoop;

    // ─────────────────────────────────────────────────────────────
    //  按键交互逻辑 (BtnB: 短按切主题，长按切模式，同时显示电量)
    // ─────────────────────────────────────────────────────────────
#ifndef LIQUIDDUCK_WAVESHARE
    // The original physical buttons still cycle all StickS3 modes.
    static bool btnBLongPressed = false;
    
    // 只要按下 BtnB 即刻唤醒/延长电量显示 3 秒
    if (hardware::input::buttonBPressed()) {
        triggerBatteryDisplay();
    }

    // 处理按下过程中的长按判定
    if (hardware::input::buttonBDown()) {
        if (!btnBLongPressed && hardware::input::buttonBHeldFor(LONG_PRESS_MS)) {
            btnBLongPressed = true;
            triggerBatteryDisplay();
            // 长按：切换模式
            int nextMode = (int)currentMode + 1;
            if (nextMode > MODE_BOTTLE) {
                nextMode = MODE_FLIP;
            }
            currentMode = (PhysicsMode)nextMode;

                        if (currentMode == MODE_FLIP) {
                hardware::display().setRotation(1);

                if (canvas.width() != 240) {
                    canvas.deleteSprite();
                    canvas.createSprite(240, 135);
                }

                initFluidForMode(currentMode);
                initParticlesFLIP();

            } else {
                hardware::display().setRotation(0);

                if (canvas.width() != 135) {
                    canvas.deleteSprite();
                    canvas.createSprite(135, 240);
                }

                if (fluid) {
                    flip_destroy(fluid);
                    fluid = nullptr;
                }

                initFluidForMode(currentMode);
            }
            duck.x = duck.lastX = screen_to_sim_x(240 / 2.0f);
            duck.y = duck.lastY = screen_to_sim_y(135 / 2.0f);
            duck.vx = duck.vy = 0.0f;
            frameEnergy = 0.0f;
            vibrLevel = 0.0f;
            playKeyTone(); // 给个声音反馈
            Serial.println("Mode Switched via Long Press");
        }
    }
    
    // 处理释放时的逻辑
    if (hardware::input::buttonBReleased()) {
        triggerBatteryDisplay();
        if (!btnBLongPressed) {
            // 短按：
            if (currentMode == MODE_FLIP) {
                switchTheme();
                playKeyTone();
            } else {
                // 像素、晶莹流体与拟真海水模式下短按切换颜色调色盘
                currentPixelPaletteIndex = (currentPixelPaletteIndex + 1) % PIXEL_PALETTE_COUNT;
                playKeyTone();
                Serial.printf("Pixel/Ocean Theme Switched: Index=%d\n", currentPixelPaletteIndex);
            }
        }
        btnBLongPressed = false; // 重置长按标志
    }
#endif

    if (hardware::imu::isEnabled()) {
        hardware::imu::update();

        float ax = 0.0f;
        float ay = 0.0f;
        float az = 0.0f;

        #ifdef LIQUIDDUCK_WAVESHARE

                bool accelValid = hardware::imu::getPlanarAccel(
                    &ax, &ay
                );

        #else

                bool accelValid = hardware::imu::getAccel(
                    &ax, &ay, &az
                );

        #endif

        #ifdef LIQUIDDUCK_WAVESHARE

        if (!accelValid)
        {
            ax = 0.0f;
            ay = 0.0f;
            az = 0.0f;

            imuGX = 0.0f;
            imuGY = 0.0f;
        }

        #endif
        
        // ── 休眠逻辑 ──────────────────────────────────────────────
        static bool isSleeping = false;
        static float lastAx = 0.0f, lastAy = 0.0f, lastAz = 0.0f;
        static uint32_t lastMotionMs = millis();

        float deltaA = sqrtf(powf(ax - lastAx, 2) + powf(ay - lastAy, 2) + powf(az - lastAz, 2));
        lastAx = ax; lastAy = ay; lastAz = az;

        bool isCharging = hardware::power::isCharging();
        bool hasInput = hardware::input::keyboardPressed() || hardware::input::buttonAPressed() || hardware::input::buttonBPressed();

        if (isSleeping) {
            if (deltaA > WAKE_IMU_THRESHOLD || hasInput) {
                isSleeping = false;
                hardware::display().wakeup();
                hardware::display().setBrightness(SYSTEM_BRIGHTNESS);
                lastMotionMs = millis();
            } else {
                delay(50);
                return;
            }
        } else {
            if (deltaA > SLEEP_IMU_THRESHOLD || hasInput || isCharging) {
                lastMotionMs = millis();
            }

            if (hardware::power::available() &&
                millis() - lastMotionMs > SLEEP_TIMEOUT_MS) {
                isSleeping = true;
                hardware::display().setBrightness(0);
                hardware::display().sleep();
                return;
            }
        }

        #ifdef LIQUIDDUCK_WAVESHARE

            float rawX = ay;
            float rawY = -ax;

        #else

            float rawX = -ax;
            float rawY = ay;

#endif
        
        // 【死区过滤】完全复刻原项目的静止防沸腾机制
        if (fabsf(rawX) < IMU_DEADZONE) rawX = 0.0f;
        if (fabsf(rawY) < IMU_DEADZONE) rawY = 0.0f;
        
        float targetGX = rawX * GRAVITY_STRENGTH;
        float targetGY = rawY * GRAVITY_STRENGTH;
        
        // 【低通滤波】恢复传感器的平滑过滤，防止微小噪点引发的持续抖动
        if (abs(targetGX - imuGX) > 1.5f) imuGX = imuGX * (1.0f - IMU_LPF_ALPHA) + targetGX * IMU_LPF_ALPHA;
        if (abs(targetGY - imuGY) > 1.5f) imuGY = imuGY * (1.0f - IMU_LPF_ALPHA) + targetGY * IMU_LPF_ALPHA;

        // 统一更新旋转角度，供小黄鸭和云朵同步使用
        float targetAngle = 0.0f;
        float mSq = imuGX * imuGX + imuGY * imuGY;
        if (mSq > 100.0f) { 
            targetAngle = atan2f(-imuGX, imuGY + 0.0001f) * (180.0f / M_PI);
        }
        
        float angleDiff = targetAngle - duck.angle;
        while (angleDiff > 180.0f) angleDiff -= 360.0f;
        while (angleDiff < -180.0f) angleDiff += 360.0f;

        float angleAcc = angleDiff * DUCK_ROT_STIFFNESS;
        duck.aVel += angleAcc;
        duck.aVel *= (1.0f - DUCK_ROT_DAMPING);
        duck.angle += duck.aVel;
    }
    
#ifdef LIQUIDDUCK_WAVESHARE
    if (currentMode == MODE_FLIP)
    {
        updateClouds(dt);
    }

    // Both Waveshare solvers use the same bounded fixed timestep.
    static float physicsAccumulator = 0.0f;
    static PhysicsMode previousMode = currentMode;
    constexpr float FIXED_PHYSICS_DT = 1.0f / 60.0f;
    constexpr int MAX_PHYSICS_STEPS = 3;

    if (previousMode != currentMode)
    {
        physicsAccumulator = 0.0f;
        previousMode = currentMode;
        // Allocation time from the previous mode is not simulation time.
        dt = FIXED_PHYSICS_DT;
    }

    physicsAccumulator += dt;
    const float maxAccumulatedTime = FIXED_PHYSICS_DT * MAX_PHYSICS_STEPS;
    if (physicsAccumulator > maxAccumulatedTime)
    {
        physicsAccumulator = maxAccumulatedTime;
    }

    int steps = 0;
    while (physicsAccumulator >= FIXED_PHYSICS_DT && steps < MAX_PHYSICS_STEPS)
    {
        if (currentMode == MODE_FLIP)
        {
            physicsStepFLIP(FIXED_PHYSICS_DT);
        }
        else
        {
            physicsStepBOTTLE(FIXED_PHYSICS_DT);
        }
        physicsAccumulator -= FIXED_PHYSICS_DT;
        ++steps;
    }
#else
    // Preserve the original StickS3 physics stepping.
    updateClouds(dt);
    if (currentMode == MODE_FLIP)
    {
        float flipDt = dt * 0.5f;
        physicsStepFLIP(flipDt);
        physicsStepFLIP(flipDt);
    }
    else
    {
        physicsStepBOTTLE(dt);
    }
#endif

    if (currentMode == MODE_FLIP) renderFrameFLIP();
    else renderFrameBOTTLE();
    updateVibrator(); // 震动引擎：每帧采集能量并更新 PWM 输出
    fpsCount++;

        uint32_t now = millis();

        if (now - fpsLastMs >= 1000)
        {
            fpsDisplay = fpsCount;
            fpsCount = 0;
            fpsLastMs = now;

        #ifdef LIQUIDDUCK_WAVESHARE

            Serial.printf(
                "Mode: %s | FPS: %d | Heap: %lu | PSRAM: %lu | "
                "Gravity X: %.1f | Gravity Y: %.1f\n",
                waveshareModeName(currentMode),
                fpsDisplay,
                (unsigned long)ESP.getFreeHeap(),
                (unsigned long)ESP.getFreePsram(),
                imuGX,
                imuGY
            );

        #endif
}
}
