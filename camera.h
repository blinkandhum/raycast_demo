/* 
    Encapsulate a 3d camera. 

    TODO

*/
#ifndef MAT44_H
#define MAT44_H
#include "vector3.h"

struct Mat44 {
    Vec3d multiply(const Vec3d& vector) const; 
    float cells[16]{}; // leaving public for debugging purposes
};

// API only allows rotating azimuth and elevation. suitable for current demo but not library...
void orbitAzimuth(float radians); // adds radians to our lazimuth and calls _calc()
void orbitElevation(float radians); // adds radians to our elevation and calls _calc()
void setDistanceFromOrigin(float d); // our camera orbits a sphere with this radius around origin
Mat44& getWorldToCameraMatrix(); // returns on-the-fly matrix from forward, right, up, and position
// Mat44 getCameraToWorldMatrix(); // returns above.inverse()
const Vec3d& getCameraPosition(); 

Vec3d transformPoint(const Vec3d& pt, const Mat44& M) {

    // We treat the input point as a 4D row vector [pt.x, pt.y, pt.z, 1]
    // The transformation is a dot product of the vector against each of the matrix columns.

    Vec3d result;
    const float* m = M.cells; 
    // Calculate the new X component (Dot product of V and Column 0)
    // M.m[0] is Row 0, Col 0 (R.x)
    // M.m[4] is Row 1, Col 0 (U.x)
    // M.m[8] is Row 2, Col 0 (F.x)
    // M.m[12] is Row 3, Col 0 (0)
    result.x = pt.x * m[0] + pt.y * m[4] + pt.z * m[8] + 1.0f * m[12];

    // Calculate the new Y component (Dot product of V and Column 1)
    // M.m[1] is Row 0, Col 1 (R.y)
    // M.m[5] is Row 1, Col 1 (U.y)
    // M.m[9] is Row 2, Col 1 (F.y)
    // M.m[13] is Row 3, Col 1 (0)
    result.y = pt.x * m[1] + pt.y * m[5] + pt.z * m[9] + 1.0f * m[13];

    // Calculate the new Z component (Dot product of V and Column 2)
    // M.m[2] is Row 0, Col 2 (R.z)
    // M.m[6] is Row 1, Col 2 (U.z)
    // M.m[10] is Row 2, Col 2 (F.z)
    // M.m[14] is Row 3, Col 2 (0)
    result.z = pt.x * m[2] + pt.y * m[6] + pt.z * m[10] + 1.0f * m[14];

    // for rigid body transforms (view/world matrices), W will always be 1, 
    // so we return Vec3d directly, no need to divide by w
    return result;
}

static float azimuth{};   // 0 - 2PI
static float elevation{}; // -PI - PI; clamped to n% this range to avoid true vertical camera
static const float MAX_ELEVATION = 0.8f; 
static float distance{100}; // 
static const Vec3d WORLD_UP{0,1,0}; 

static Vec3d position{ 0.0, 3.0,distance}; // slightly above ground, distance away from origin on Z
// static Vec3d lookat{}; // commented out since our initial use cases always look at world origin
static Vec3d forward{}; 
static Vec3d right{};
static Vec3d up{};
static Mat44 WTC{}; 
// static Mat44 CTW{}; 

void printMat44(const Mat44& m) {
    const float* c = m.cells; 
    printf("Mat44 { %.2f %.2f %.2f %.2f \n"
                   "%.2f %.2f %.2f %.2f \n"
                   "%.2f %.2f %.2f %.2f \n"
                   "%.2f %.2f %.2f %.2f }\n", 
    c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7], 
    c[8], c[9], c[10], c[11], c[12], c[13], c[14], c[15]);
}

void _calc(); 

#ifdef BAH_CAMERA_IMPLEMENTATION

const Vec3d& getCameraPosition() { 
    return position; 
}

void orbitAzimuth(float radians) {
    azimuth += radians; 
    _calc(); 
}
void orbitElevation(float radians) {
    elevation += radians;
    _calc();
}
void setDistanceFromOrigin(float d) {
    if (d <= 0) {
        // Q: prior to learning the STL strings and io, what is C-style 
        // way to write to stderr and or report a non-fatal error?
        printf("Camera distance must be postive and non-zero: %f\n", d); 
        return;
    }
    distance = d; 
    _calc();
}

Mat44& getWorldToCameraMatrix() {
    return WTC; 
}

Vec3d Mat44::multiply(const Vec3d& v) const {
    return {
        cells[0]*v.x + cells[1]*v.y + cells[2]*v.z + cells[3]*1.0f, 
        cells[4]*v.x + cells[5]*v.y + cells[6]*v.z + cells[7]*1.0f, 
        cells[8]*v.x + cells[9]*v.y + cells[10]*v.z + cells[11]*1.0f  
    };
    // float  w = cells[12]*v.x + cells[13]*v.y + cells[14]*v.z + cells[15]*1.0f; 
    // Since demo only uses orthagonal camera matrix, no perspective projection, 
    // our "w" values are always 1
}

void _calc() { // uses azimuth and elevation to derive position, forward, right, and up
    position.x = distance * cos(elevation) * sin(azimuth);
    position.y = distance * sin(elevation);
    position.z = distance * cos(elevation) * cos(azimuth);

    forward.x = -position.x; 
    forward.y = -position.y; 
    forward.z = -position.z;
    forward.normalize();
 
    right = WORLD_UP.crossProduct(forward);
    right.normalize();

    up    = right.crossProduct(forward);
    up.normalize();

     /* 
        Attempting inverse of camera to world for a rigid body:

        Since we are using MxV applied to our world coords, 
        we want column-vector approach, where our bases are given as columns.

        For world-to-cam:
            1) Transpose rotation portion; top-left 3x3 should have cam bases as rows
            2) Multiply camera position by this rotated matrix. 
            3) Invert previous to get translation, put in 4th column (or row?...) 
    
    */
    const Vec3d& T = position; 
    const Vec3d& R = right;   // X basis of camera space
    const Vec3d& U = up;      // Y basis of camera space
    const Vec3d& F = forward; // Z basis of camera space

    WTC = {
        R.x,  R.y,  R.z,  -1 * (R.x*T.x + R.y*T.y + R.z*T.z), 
        U.x,  U.y,  U.z,  -1 * (U.x*T.x + U.y*T.y + U.z*T.z), 
        F.x,  F.y,  F.z,  -1 * (F.x*T.x + F.y*T.y + F.z*T.z), 
        0,    0,    0,    1
    };

    // WTC = {
    //     R.x,  R.y,  R.z,  T.x, 
    //     U.x,  U.y,  U.z,  T.y, 
    //     F.x,  F.y,  F.z,  T.z, 
    //     0,    0,    0,    1
    // }; 
}


#endif 
#endif 