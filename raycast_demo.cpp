/* 
    This demo creates a scene of only spheres, and renders them using raycasting, 
    to learn the algorithms and while learning C++. 

    I'm deliberately using oldPGE only for a window, setting pixels, and for 
    future demos in C++. 

THIS is what I'm needing help figuring out:

The current main issue is that the world-to-cam matrix (in camera.h) *appears* 
to work, and indeed the drawn world axes seem to move correctly with camera movement, 
but the balls themselves tell a different story, and I cannot isolate 
where the math error(s) are. 

    Note that I'm using C-style printf() because I'm working through the book 
    C++ Crash Course, which does not get to STL until several hundred pages in. 

    Also note, I am intentionally moving the entire scene into camera space
    rather than move the camera into world space, on the premise that xforming
    50-500 balls' centers is cheaper than moving 120,000 view rays per frame. 
    Likewise my naive octant spatial partitioning is me trying to learn the hard 
    way how different "optimizations" impact performance; I have todo list to 
    then do a 4x4x4 fixed cell grid, then 8x8x8. 
*/

#define OLC_PGE_APPLICATION
#include "olcPixelGameEngine.h"
#include "raycast_demo.h"
#define BAH_CAMERA_IMPLEMENTATION
#include "camera.h"
#include <cmath>
#include <algorithm>
#include <vector>
#include <cstdlib>
#include <cstdio>

#ifdef DEBUG
// TODO abort without triggering apple error reporting
#define ASSERT(expr)                                                                \
    do {                                                                            \
        if (!(expr)) {                                                              \
            fprintf(stderr, "ASSERT FAILED\n  expr: %s\n  file: %s\n  line: %d\n",  \
                #expr, __FILE__, __LINE__);                                         \
        }                                                                           \
    } while (0);

#else
#define ASSERT(expr) ;
#endif


class RayTracer : public olc::PixelGameEngine {
    std::vector<Ball> scene; 
    float nearPlaneWidth; // in lieu of camera projection used in 3d mesh rasterizer
    float nearPlaneHeight; // corresponds to defining the near plane in that case. 
                            // TODO -- in what coordinate space? get aspie about it. 
    Vec3d lightDir; 

    std::vector<const Ball*> octantBuckets[8]; // our naive spatial paritioning approach

public:
    RayTracer(); 
// PGE lifecycle
    bool OnUserCreate() override;
    bool OnUserUpdate(float fElapsedTime) override; 

    void createScene(); 
    void drift(float fElapsedTime);

    olc::Pixel doRayTrace(int x, int y);
    olc::Pixel getSkyPixel(int x, int y); 

    void handleKeyInputs(); 

    void fillOctantBuckets(); 
    void drawAxes(); 

#ifdef DEBUG
    void runTests(); 
#endif 
};

///////////////   MAIN   ///////////////////////

int main(int argc, char** argv) {
    RayTracer demo;
#ifdef DEBUG
    if (argc > 1 && strcmp(argv[1], "--test") == 0) {
        demo.runTests();
        return 0;
    }
#endif 
    if (demo.Construct(WIDTH, HEIGHT, PIXEL_SCALE, PIXEL_SCALE, FULLSCREEN, VSYNC))  
        demo.Start();
    return 0;
}


/* 
    RayTracer implementation
*/

RayTracer::RayTracer() : 
        lightDir(LIGHT_DIR)
{ 
    orbitAzimuth(0); // TODO this is misleading, adds zero, does not set to zero
    orbitElevation(0);

    lightDir.normalize();
    nearPlaneWidth = 2.0 * std::tan(FOV/2.0);
    nearPlaneHeight = nearPlaneWidth / ASPECT; 

    for (auto& bucket : octantBuckets)
        bucket.reserve(NUM_BALLS); 

    sAppName = "Ray marching/tracing demo"; 
}

bool RayTracer::OnUserCreate() {
    SetPixelMode(olc::Pixel::Mode::NORMAL);
    createScene(); 
    return true;
}

bool RayTracer::OnUserUpdate(float fElapsedTime) {
    Clear(olc::BLACK); 
    drift(fElapsedTime);

    Mat44 WTC = getWorldToCameraMatrix();
    // lightDir = WTC.multiply(LIGHT_DIR); // TODO why does this do what it does?
    // lightDir.normalize(); // TODO maybe unneeded here

    for (Ball& ball : scene) {
        ball.xformedPosition = WTC.multiply(ball.position); 
        ASSERT( ball.xformedPosition.z > ball.radius); 
    }
    fillOctantBuckets();

    for (int x=0; x<WIDTH; x++) {
        for (int y=0; y<HEIGHT; y++) {
            olc::Pixel pixel = doRayTrace(x,y);
            GetDrawTarget()->SetPixel(x,y, pixel); 
        }
    }

    drawAxes();
    handleKeyInputs(); 

    if (GetKey(olc::Key::ESCAPE).bHeld)
        return false; 
    return true;
}

void RayTracer::handleKeyInputs() {
    if (GetKey(olc::Key::SPACE).bPressed)
        createScene();

    // TODO mouse movement
    if (GetKey(olc::Key::LEFT).bHeld)
        orbitAzimuth(PAN_SPEED); 
    if (GetKey(olc::Key::RIGHT).bHeld)
        orbitAzimuth(-PAN_SPEED); 
    if (GetKey(olc::Key::UP).bHeld)
        orbitElevation(PAN_SPEED); 
    if (GetKey(olc::Key::DOWN).bHeld)
        orbitElevation(-PAN_SPEED); 

}

olc::Pixel RayTracer::doRayTrace(int x, int y) {
    static Vec3d rayDir{}; 
    static std::vector<size_t> octantsToVisit{};
    static bool visitedBalls[NUM_BALLS];
    static std::vector<RayHit> hits{}; 

    // rayDir is out param set here
    getNormalizedRay(x,y, rayDir, WIDTH, HEIGHT, 
                    nearPlaneWidth, nearPlaneHeight, NEAR_PLANE_DIST); 
    octantsToVisit.clear(); 
    std::memset(visitedBalls, 0, NUM_BALLS);
    hits.clear(); 
    
    for (size_t o=0; o<8; o++) { 
        auto& oct = octants[o]; 
        if (rayIntersectsOctant({0,0,0}, rayDir, oct)) {
            octantsToVisit.push_back(o); 
        }
    }
  
    // TODONT sort octantsToVisit by distance from camera
    // problem with this is, due to ball radii, would need to check at least
    // next closest octant, and with avg 2-4 octants per ray, would be very little gain
    // to exit early, saving avg 0-2 octant checks on rays hitting ball in first oct checked
    for (size_t octantID : octantsToVisit) {
        auto& bucket = octantBuckets[octantID]; 
        for (const Ball* bPtr : bucket) {
            ASSERT(bPtr->xformedPosition.z - bPtr->radius > 0); // all should be in front of camera 
            size_t ballIndex = bPtr - &scene[0]; 
            if (visitedBalls[ballIndex]) continue; 
            visitedBalls[ballIndex] = true; 

            RayHit hit = rayIntersectsSphere(Vec3d{0,0,0}, 
                        rayDir, 
                        bPtr->xformedPosition, 
                        bPtr->radius, (void*)bPtr);
            if (hit.hit) {
                hits.push_back(hit); 
            }
        }
    }
    
    if (hits.size() > 0) {
        auto const& closest = std::min_element(hits.begin(), hits.end(),
            [](const RayHit& a, const RayHit& b) { return a.t < b.t; }); // comparator lambda
        Ball* ballPtr = ((Ball*) closest->hitObject);
        olc::Pixel color = ballPtr->color;
        Vec3d normal = closest->hitPoint; 
        normal.subtract(ballPtr->xformedPosition); 
        normal.normalize();
        float intensity = normal.dotProduct(lightDir) + 1.0f ; /// 2.0f; 
        color *= intensity; 
        return color;
    }
    return getSkyPixel(x,y);  
}

// TODO use constants for scene boundary range, ball max movement, ball radius, and ball "max" color
void RayTracer::createScene() {
    scene.clear();
    std::srand(static_cast<unsigned>(std::time(nullptr)));
    for (int i = 0; i < NUM_BALLS; i++) {
        // Position randoms 
        float px = static_cast<float>(std::rand()) / RAND_MAX;
        float py = static_cast<float>(std::rand()) / RAND_MAX;
        float pz = static_cast<float>(std::rand()) / RAND_MAX;
        
        // Movement randoms
        float mx = static_cast<float>(std::rand()) / RAND_MAX * 2.0 - 1.0;
        float my = static_cast<float>(std::rand()) / RAND_MAX * 2.0 - 1.0;
        float mz = static_cast<float>(std::rand()) / RAND_MAX * 2.0 - 1.0;
        
        // Radius random 
        float rr = static_cast<float>(std::rand()) / RAND_MAX;
        
        // color randoms 
        float cr = static_cast<float>(std::rand()) / RAND_MAX;
        float cg = static_cast<float>(std::rand()) / RAND_MAX;
        float cb = static_cast<float>(std::rand()) / RAND_MAX;
        
        scene.push_back({
            Vec3d{px*50-25, py*20, pz*50-25},     // position, 
            {},                                   // xformed positions zero initialized
            Vec3d{mx*DRIFT_SPEED, my*DRIFT_SPEED, mz*DRIFT_SPEED},    // movement  
            rr*5 + 1,                             // radius
            olc::Pixel(cr*255, cg*180, cb*50)     // color
        });
    }
}

void RayTracer::drift(float deltaTime) {
        for (Ball& b : scene) {
            Vec3d movement = b.movement;
            movement.multiply(deltaTime); 
            b.position.add(movement); 
            if (b.position.x < -SCENE_BOUNDS || b.position.x > SCENE_BOUNDS)
                b.movement.x *= -1; 
            if (b.position.y < -SCENE_BOUNDS || b.position.y > SCENE_BOUNDS)
                b.movement.y *= -1; 
            if (b.position.z < -SCENE_BOUNDS || b.position.z > SCENE_BOUNDS)
                b.movement.z *= -1; 
        }
    }

olc::Pixel RayTracer::getSkyPixel(int x, int y) {
    float fy = static_cast<float>(y) / static_cast<float>(HEIGHT);  // 0-1
    fy -= 0.5f; // -0.5 - 0.5
    fy *= 2.0f; // -1 - 1
    if (fy > 0) {
        fy = 1.0f-fy; 
        return olc::Pixel(fy*100.0f, fy*240.0f, fy*255.0f); 
    }
    fy *= -1; 
    return olc::Pixel(fy*255.0f, 150, 255); 
}

void RayTracer::fillOctantBuckets() {
    for (auto& bucket : octantBuckets) {
        bucket.clear();
    }

    for (const Ball& ball : scene) {
        for (size_t i=0; i<8; i++) {
            const Vec3d& octant = octants[i]; 
            auto& bucket = octantBuckets[i]; 
            if (ballOverlapsOctant(ball, octant))
                bucket.push_back(&ball); 
        }
    }
}

olc::vi2d getScreenCoord(const Vec3d& p) {
    // perspective divide
    float fx = (p.x / -p.z); 
    float fy = (p.y / -p.z);
    // scale to screen
    int sx = static_cast<int>((fx + 1.0f) * 0.5f * WIDTH);
    int sy = static_cast<int>((1.0f - fy) * 0.5f * HEIGHT);
    return {sx, sy};
}

void RayTracer::drawAxes() {
    Mat44 WTC = getWorldToCameraMatrix();
    Vec3d origin = WTC.multiply({0,0,0});
    Vec3d x = WTC.multiply({10,0,0}); 
    Vec3d y = WTC.multiply({0,10,0}); 
    Vec3d z = WTC.multiply({0,0,10});

    DrawLine(getScreenCoord(origin), getScreenCoord(x), olc::RED); 
    DrawLine(getScreenCoord(origin), getScreenCoord(y), olc::GREEN); 
    DrawLine(getScreenCoord(origin), getScreenCoord(z), olc::BLUE); 
}

#ifdef DEBUG
/*
TODO:
    - Unit test: 
        - Hit test is correctly returning nearest hit
            - All hits are + distance
        - Correctness of cam-to-world, and world-to-cam matrices
            - More than round-trip; verify some concrete transforms
        - camera orbit stuff
        - Ray vs AABB
        - Ray vs sphere
        - every other pure function -- Vec3d, etc.
    - Inline assert: 
        - A scene evenly distributed should be ~even among buckets (octants)
    - Perf test: 
        - Contrived doRayTrace(x,y)
        - Ray vs AABB
        - Ray vs sphere
        - Fill buckets
        - Compare with or without octant optimization (requires refactoring to switch)
        - " with moving everything into camera space vs moving view rays into world space
        - " with cached LUT of view rays
        - " with 4x4x4 (64) grid cells
*/
void RayTracer::runTests() {
    // Mat44 WTC = getWorldToCameraMatrix(); 
    // // Mat44 CTW = getCameraToWorldMatrix();

    // Vec3d vec{10,20,30}; 
    // Vec3d cam = WTC.multiply(vec); 
    // // Vec3d world = CTW.multiply(cam); 

    // ASSERT(equalsEpsilon(vec, world)); 
    // ASSERT(! equalsEpsilon(vec, cam)); 

    ASSERT(lightDir.length() == 1);
    createScene();
    ASSERT(scene.size() == NUM_BALLS)
}
#endif 
