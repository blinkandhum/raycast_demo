#ifndef VECTOR3_H
#define VECTOR3_H

#include <cmath> 

struct Vec3d {
    float x, y, z;
    Vec3d(float x=0, float y=0, float z=0) : x(x), y(y), z(z) {}

    void add(const Vec3d& other); // todo overload operators + - * and ...?
    void subtract(const Vec3d& other); 
    void multiply(float n); 
    void normalize(); 
    float length() const; 
    float dotProduct(const Vec3d& other) const;  
    Vec3d crossProduct(const Vec3d& other) const; 
};


void printVec3d(const Vec3d& v) {
    printf("Vec3d{%.2f, %.2f, %.2f}\n", v.x, v.y, v.z); 
}
bool equalsEpsilon(const Vec3d& a, const Vec3d& b, float epsilon = 1e-6f) {
    return std::fabs(a.x - b.x) < epsilon &&
           std::fabs(a.y - b.y) < epsilon &&
           std::fabs(a.z - b.z) < epsilon;
}


void Vec3d::normalize() {
    float len = this->length();
    x /= len; 
    y /= len; 
    z /= len; 
}

float Vec3d::length() const {
    return std::sqrt(x*x + y*y + z*z); 
}

void Vec3d::add(const Vec3d& other) {
    x += other.x; 
    y += other.y; 
    z += other.z; 
}

void Vec3d::subtract(const Vec3d& other) {
    x -= other.x; 
    y -= other.y; 
    z -= other.z; 
}

void Vec3d::multiply(float n) {
    x *= n; 
    y *= n; 
    z *= n; 
}

float Vec3d::dotProduct(const Vec3d& other) const {
    return x*other.x + y*other.y + z*other.z; // note how similar to distance formula
}

Vec3d Vec3d::crossProduct(const Vec3d& other) const {
    return {
        y * other.z - z * other.y,
        z * other.x - x * other.z,
        x * other.y - y * other.x
    };
}

#endif 