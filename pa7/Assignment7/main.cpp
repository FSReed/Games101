#include "Renderer.hpp"
#include "Scene.hpp"
#include "Triangle.hpp"
#include "Sphere.hpp"
#include "Vector.hpp"
#include "global.hpp"
#include <chrono>
#include <string>

// In the main function of the program, we create the scene (create objects and
// lights) as well as set the options for the render (image width and height,
// maximum recursion depth, field-of-view, etc.). We then call the render
// function().
int main(int argc, char** argv)
{

    // Change the definition here to change resolution
    Scene scene(784, 784);

    Material* red = new Material(DIFFUSE, Vector3f(0.0f));
    red->Kd = Vector3f(0.63f, 0.065f, 0.05f);
    Material* green = new Material(DIFFUSE, Vector3f(0.0f));
    green->Kd = Vector3f(0.14f, 0.45f, 0.091f);
    Material* white = new Material(DIFFUSE, Vector3f(0.0f));
    white->Kd = Vector3f(0.725f, 0.71f, 0.68f);
    Material* light = new Material(DIFFUSE, (8.0f * Vector3f(0.747f+0.058f, 0.747f+0.258f, 0.747f) + 15.6f * Vector3f(0.740f+0.287f,0.740f+0.160f,0.740f) + 18.4f *Vector3f(0.737f+0.642f,0.737f+0.159f,0.737f)));
    light->Kd = Vector3f(0.65f);
    Material* white_mf = new Material(MICROFACET, Vector3f(0.0f));
    white_mf->ior = 1.5f;
    white_mf->Kd = Vector3f(0.725f, 0.71f, 0.68f);
    Material* cu = new Material(CU, Vector3f(0.0f));
    cu->Kd = Vector3f(0.95f, 0.55f, 0.32f);
    Material* cloth = new Material(CLOTH, Vector3f(0.0f));
    cloth->Kd = Vector3f(0.97, 0.96, 0.92); // Silver

    MeshTriangle floor("../models/cornellbox/floor.obj", white);
    const std::string mode = argc > 1 ? argv[1] : "cu";
    if (mode != "cu" && mode != "mf" && mode != "cloth" && mode != "boxes") {
        std::cerr << "Usage: RayTracing [cu|mf|cloth|boxes]\n";
        return 1;
    }
    Material* finish = mode == "mf" ? white_mf : mode == "cloth" ? cloth : cu;
    Sphere sphere(Vector3f(278.f, 175.f, 280.f), 175.f, finish);
    MeshTriangle shortbox("../models/cornellbox/shortbox.obj", white);
    MeshTriangle tallbox("../models/cornellbox/tallbox.obj", white);
    MeshTriangle left("../models/cornellbox/left.obj", red);
    MeshTriangle right("../models/cornellbox/right.obj", green);
    MeshTriangle light_("../models/cornellbox/light.obj", light);

    scene.Add(&floor);
    if (mode == "boxes") {
        scene.Add(&shortbox);
        scene.Add(&tallbox);
    } else {
        scene.Add(&sphere);
    }
    scene.Add(&left);
    scene.Add(&right);
    scene.Add(&light_);

    scene.buildBVH();

    Renderer r;

    std::cout << "Mode: " << mode << std::endl;
    auto start = std::chrono::system_clock::now();
    r.Render(scene);
    auto stop = std::chrono::system_clock::now();

    std::cout << "Render complete: \n";
    std::cout << "Time taken: " << std::chrono::duration_cast<std::chrono::hours>(stop - start).count() << " hours\n";
    std::cout << "          : " << std::chrono::duration_cast<std::chrono::minutes>(stop - start).count() << " minutes\n";
    std::cout << "          : " << std::chrono::duration_cast<std::chrono::seconds>(stop - start).count() << " seconds\n";

    return 0;
}
