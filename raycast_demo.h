#ifndef PGE_1_H
#define PGE_1_H

#include "olcPixelGameEngine.h"
#include "vector3.h"
#include <algorithm>
#include <limits>

struct Ball; 
struct RayHit; 
struct AABB; 

static const Vec3d octants[8] = {
    {-1,-1,-1}, {1,-1,-1}, {1,1,-1}, {-1,1,-1}, 
    {-1,-1, 1}, {1,-1, 1}, {1,1, 1}, {-1,1, 1} 
}; 

#ifdef DEBUG
const bool FULLSCREEN           = false; 
#else
const bool FULLSCREEN           = true; 
#endif 

const bool VSYNC                = true; 
const int32_t PIXEL_SCALE       = 2;

const auto PI                   = 3.14159265358979323846f; 
const auto WIDTH                = 400; // 200; // always start small...
const auto HEIGHT               = static_cast<int>(WIDTH * 3.0/4.0); 
const auto ASPECT               = static_cast<float>(WIDTH) / static_cast<float>(HEIGHT); 
const auto FOV                  = PI * 1/2; 
const auto NEAR_PLANE_DIST      = 1.0f;
const auto PAN_SPEED            =  PI / 90;

const auto MAX_MARCHING_STEPS   = 30; 
const auto MAX_RAY_LENGTH       = 100;
const auto NUM_BALLS            = 50; 
const auto EPSILON              = 0.2;
const auto SCENE_BOUNDS         = 25.0f;

const Vec3d LIGHT_DIR           = {-5.0, 8.0, 2.0};
const float DRIFT_SPEED         = 5.0f; 


RayHit rayIntersectsSphere(const Vec3d& rayOrigin, const Vec3d& rayDir, 
                            const Vec3d& sphereCenter, float radius, void* object); 
bool rayIntersectsOctant(const Vec3d& rayOrigin, const Vec3d& rayDir, const Vec3d octant);
bool rayIntersectsAABB(const Vec3d& rayOrigin, const Vec3d& rayDir,
                       const AABB& box,
                       float& tNear, float& tFar); 
// TODO make sig here sphere pos, radius, oct
bool ballOverlapsOctant(const Ball& ball, const Vec3d oct);
// float getSDF(const Vec3d& point, const Ball& ball);

struct Ball {
    Vec3d position;
    Vec3d xformedPosition; 
    Vec3d movement;
    float radius; 
    olc::Pixel color; 
};

struct RayHit {
    bool hit;
    float t;        // distance along ray
    Vec3d hitPoint; // optional, can calculate later
    void* hitObject; 
};

struct AABB {
    Vec3d min;
    Vec3d max;

    // ctor normalizes so any diagonally opposite corners can be passed in
    AABB(const Vec3d& a, const Vec3d& b) {
        min.x = std::min(a.x, b.x);
        min.y = std::min(a.y, b.y);
        min.z = std::min(a.z, b.z);
        max.x = std::max(a.x, b.x);
        max.y = std::max(a.y, b.y);
        max.z = std::max(a.z, b.z);
    }
};


RayHit rayIntersectsSphere(const Vec3d& rayOrigin, const Vec3d& rayDir, 
                            const Vec3d& sphereCenter, float radius, void* object) {
    static Vec3d originToSphere{}; 
    originToSphere.x = rayOrigin.x - sphereCenter.x;  
    originToSphere.y = rayOrigin.y - sphereCenter.y; 
    originToSphere.z = rayOrigin.z - sphereCenter.z; 
    float b = originToSphere.dotProduct(rayDir);
    float c = originToSphere.dotProduct(originToSphere) - radius*radius; 
    float discriminant = b*b - c;
    
    if (discriminant < 0) return {false, 0.0f, {}, object};
    
    // gives 0, 1, or 2 intersection points // TODO revisit this algoritm using wikipedia
    float t = -b - std::sqrt(discriminant);  // closest intersection
    Vec3d hitPoint = {
        rayOrigin.x + rayDir.x * t, 
        rayOrigin.y + rayDir.y * t, 
        rayOrigin.z + rayDir.z * t
    };
    return {true, t, hitPoint, object};
}

int hasPrintedOctants = 0;
bool rayIntersectsOctant(const Vec3d& rayOrigin, const Vec3d& rayDir, const Vec3d octant) { 
    Vec3d bounds = octant; // TODO this is a 8 copies per 120000 pixels
    bounds.multiply(SCENE_BOUNDS); 
    if (hasPrintedOctants < 8) {
        hasPrintedOctants++;
        printVec3d(bounds);
    }
    AABB aabb{{0,0,0}, bounds}; 
    float tNear, tFar; // unused here...
    return rayIntersectsAABB(rayOrigin, rayDir, aabb, tNear, tFar); 
} 

bool ballOverlapsOctant(const Ball& ball, const Vec3d octantDir) { 
    const Vec3d& pos = ball.xformedPosition; 
    const float& r = ball.radius;
    if (octantDir.x < 0 && pos.x - r > 0) return false; 
    if (octantDir.x > 0 && pos.x + r < 0) return false;
    if (octantDir.y < 0 && pos.y - r > 0) return false; 
    if (octantDir.y > 0 && pos.y + r < 0) return false;
    if (octantDir.z < 0 && pos.z - r > 0) return false; 
    if (octantDir.z > 0 && pos.z + r < 0) return false;    
    return true; 
} 


bool rayIntersectsAABB(const Vec3d& rayOrigin, const Vec3d& rayDir,
                       const AABB& box,
                       float& tNear, float& tFar)
{
    tNear = -std::numeric_limits<float>::infinity();
    tFar  =  std::numeric_limits<float>::infinity();
    const Vec3d& boxMin = box.min; 
    const Vec3d& boxMax = box.max; 

    // For each axis, compute intersection with the pair of planes
    for (int i = 0; i < 3; ++i) {
        float origin = (&rayOrigin.x)[i];
        float dir    = (&rayDir.x)[i];
        float minB   = (&boxMin.x)[i];
        float maxB   = (&boxMax.x)[i];

        if (std::abs(dir) < 1e-12) {
            // Ray is parallel to this axis, must be within slab
            if (origin < minB || origin > maxB)
                return false;
        } else {
            float t1 = (minB - origin) / dir;
            float t2 = (maxB - origin) / dir;
            if (t1 > t2) std::swap(t1, t2);

            tNear = std::max(tNear, t1);
            tFar  = std::min(tFar, t2);

            if (tNear > tFar)
                return false; // slabs don't overlap, no hit
            if (tFar < 0)
                return false; // box is behind the ray
        }
    }
    return true;
}

void getNormalizedRay(int x, int y, Vec3d& outRay, 
            int WIDTH, int HEIGHT, 
            float nearPlaneWidth, float nearPlaneHeight, float NEAR_PLANE_DIST) {
    // TODO init a WxH buffer of floats to lookup outRay for any x,y, 
    // since demo is now doing all work in camera space and these should remain static

    // normalize x,y to near plane space -1 - 1 range; 0,0 becomes center 
    float fx = static_cast<float>(x)/static_cast<float>(WIDTH) * 2.0 - 1.0; 
    float fy = -(static_cast<float>(y)/static_cast<float>(HEIGHT) * 2.0 - 1.0); 

    outRay.x = fx * nearPlaneWidth / 2; // TODO pre-calc halfNearPlanexxx
    outRay.y = fy * nearPlaneHeight/ 2; 
    outRay.z = -NEAR_PLANE_DIST; 
    outRay.normalize();
}

// TODO make member of Ball and later its base class
// float getSDF(const Vec3d& point, const Ball& ball) {
//     // Don't copy - calculate directly
//     float dx = point.x - ball.position.x;
//     float dy = point.y - ball.position.y;
//     float dz = point.z - ball.position.z;
//     return std::sqrt(dx*dx + dy*dy + dz*dz) - ball.radius;
// }


#endif 