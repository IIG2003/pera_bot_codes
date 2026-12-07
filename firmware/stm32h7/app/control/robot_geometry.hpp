// The robot's geometry in ONE place: Design 3 "Slim" (cad/chassis_optimized/make_option3_slim.py), travel pose
// (arm stowed +62 deg, jaws at block width). Everything that depends on the robot's shape reads it from here:
// sensing.hpp (ToF positions), mission_brain.hpp (outline for turn checks), maze.hpp (spin circle), the motion
// defaults (track, line-sensor offset). Robot frame = CAD frame: x forward, y left, mm; the wheel axle is x = +8.
// Measured from the CAD / sim/physics/perabots_d3.xml (export_design3.py).
#pragma once

namespace robot {

// PB_DESIGN selects the robot: 4 = KATI, Design 4 "Pocket" (make_option4_compact.py), the robot since 8 Dec 2026.
// 3 = the retired Design 3 "Slim", kept only so old logs can be replayed.
#ifndef PB_DESIGN
#define PB_DESIGN 4
#endif
#if PB_DESIGN == 4
// Design 4 "Pocket": 108 mm wide over the tyres, 90 mm body, track 89 mm, rear wall 75.5 mm behind the origin;
// the same arm / mast moved 7 mm back (PIV4_X 13.5 vs 20.5). Values from make_option4_compact.py (TOF4 etc.).
inline constexpr float kAxleX = 8.0f;
inline constexpr float kTrackMm = 89.0f;
inline constexpr float kWheelMm = 43.8f;
inline constexpr float kLineAheadMm = 29.3f;       // QTR row at x = 41.3 + LINE4_DX(-4) = 37.3
inline constexpr float kSpinRadiusMm = 94.9f;      // rear corners (-75.5, +-45): 190 mm circle

struct TofPose { float x, y, yaw_deg; };
inline constexpr TofPose kTof[8] = {{29.1f, 0.0f, 0.0f},     {25.2f, 29.8f, 45.0f},   {25.2f, -29.8f, -45.0f},
                                    {-20.5f, 46.5f, 70.0f},  {-20.5f, -46.5f, -70.0f}, {-46.0f, 47.1f, 90.0f},
                                    {-46.0f, -47.1f, -90.0f}, {-77.6f, 0.0f, 180.0f}};
inline constexpr float kOutline[3][4] = {
    {-83.5f, 19.0f, -45.0f, 45.0f},   // body (base 27 mm nose, rear wall -75.5, 90 mm wide)
    {-22.0f, 22.0f, -54.0f, 54.0f},   // wheels (tyre radius 21.9, outer face 54 mm)
    {19.0f, 84.0f, -37.0f, 47.0f},    // arm: travel (-48, open) and stowed (+62, closed), 7 mm further back than D3
};
inline constexpr float kHalfWidthMm = 54.0f;
inline constexpr float kJawSeatMm = 60.0f;        // piece centre between the open jaws, ahead of the axle (CAD, arm -48)
#else


inline constexpr float kAxleX = 8.0f;
inline constexpr float kTrackMm = 105.0f;          // wheel centres (Design 2 was 139)
inline constexpr float kWheelMm = 43.8f;           // RB0003 tyre, true diameter
inline constexpr float kLineAheadMm = 25.3f;       // QTR-8RC row ahead of the axle (x = 33.3)
inline constexpr float kSpinRadiusMm = 105.6f;     // farthest point from the axle (rear body corners): 211 mm circle

struct TofPose { float x, y, yaw_deg; };
// ToF1..8 = ds_f, ds_fl45, ds_fr45, ds_fl70, ds_fr70, ds_l, ds_r, ds_b (make_option3_slim.TOF3)
inline constexpr TofPose kTof[8] = {{36.1f, 0.0f, 0.0f},     {30.5f, 38.5f, 45.0f},   {30.5f, -38.5f, -45.0f},
                                    {-20.5f, 52.5f, 70.0f},  {-20.5f, -52.5f, -70.0f}, {-44.0f, 53.1f, 90.0f},
                                    {-44.0f, -53.1f, -90.0f}, {-86.6f, 0.0f, 180.0f}};

// Outline around the AXLE (x - 8): rectangles x0, x1, y0, y1 (mm). Body, wheels, arm. The arm box covers BOTH poses it
// travels in (it moves between them at the start of a mission):
//   travel / camera-clear (arm -48 deg, jaws open 60): x up to 84 mm ahead of the axle, y -37..+47 (jaws 12 mm above
//     the floor; the camera sees 96 % of its forward view instead of 72 %)
//   stowed (+62 deg, closed 10 deg; boot pose): jaw tips 91 mm ahead of the axle, y -23..+47 (grip servo on +y)
inline constexpr float kOutline[3][4] = {
    {-94.0f, 26.0f, -51.0f, 51.0f},   // body (base, deck, canopy, caster)
    {-22.0f, 22.0f, -62.0f, 62.0f},   // wheels (tyre radius 21.9 mm)
    {26.0f, 91.0f, -37.0f, 47.0f},    // arm: travel (-48 deg, open) and stowed (+62 deg, closed) together
};
inline constexpr float kHalfWidthMm = 62.0f;
inline constexpr float kJawSeatMm = 67.0f;        // piece centre between the open jaws, ahead of the axle (CAD, arm -48)

#endif
}  // namespace robot
