//
// Created by Göksu Güvendiren on 2019-05-14.
//

#include "Scene.hpp"


void Scene::buildBVH() {
    printf(" - Generating BVH...\n\n");
    this->bvh = new BVHAccel(objects, 1, BVHAccel::SplitMethod::NAIVE);
}

Intersection Scene::intersect(const Ray &ray) const
{
    return this->bvh->Intersect(ray);
}

void Scene::sampleLight(Intersection &pos, float &pdf) const
{
    float emit_area_sum = 0;
    for (uint32_t k = 0; k < objects.size(); ++k) {
        if (objects[k]->hasEmit()){
            emit_area_sum += objects[k]->getArea();
        }
    }
    float p = get_random_float() * emit_area_sum;
    emit_area_sum = 0;
    for (uint32_t k = 0; k < objects.size(); ++k) {
        if (objects[k]->hasEmit()){
            emit_area_sum += objects[k]->getArea();
            if (p <= emit_area_sum){
                objects[k]->Sample(pos, pdf);
                break;
            }
        }
    }
}

bool Scene::trace(
        const Ray &ray,
        const std::vector<Object*> &objects,
        float &tNear, uint32_t &index, Object **hitObject)
{
    *hitObject = nullptr;
    for (uint32_t k = 0; k < objects.size(); ++k) {
        float tNearK = kInfinity;
        uint32_t indexK;
        Vector2f uvK;
        if (objects[k]->intersect(ray, tNearK, indexK) && tNearK < tNear) {
            *hitObject = objects[k];
            tNear = tNearK;
            index = indexK;
        }
    }


    return (*hitObject != nullptr);
}

// Implementation of Path Tracing
Vector3f Scene::castRay(const Ray &ray, int depth) const
{
    // TO DO Implement Path Tracing Algorithm here
    if (depth > maxDepth) return {0, 0, 0};
    Intersection curr_pos = intersect(ray);
    if (!curr_pos.happened) return {0, 0, 0};
    if (curr_pos.obj->hasEmit()) return curr_pos.m->getEmission();
    // 1. Direct light
    Vector3f l_dir{0, 0, 0};
    Intersection sample_pos{};
    float pdf = 0.f;
    sampleLight(sample_pos, pdf);
    Ray dir_ray{curr_pos.coords, normalize(sample_pos.coords - curr_pos.coords), 0};
    if (!rayBlocked(dir_ray, curr_pos, sample_pos)) {
        auto f_r = curr_pos.m->eval(dir_ray.direction, -ray.direction, curr_pos.normal);
        auto cos_theta = std::abs(dotProduct(dir_ray.direction, curr_pos.normal));
        auto cos_theta_prime = std::abs(dotProduct(dir_ray.direction, sample_pos.normal));
        auto denom = 1 / (sample_pos.coords - curr_pos.coords).norm();
        l_dir = sample_pos.emit * f_r * cos_theta * cos_theta_prime * denom * denom / std::max(pdf, EPSILON);
    }
    // 2. Indirect light
    Vector3f l_indir{0, 0, 0};
    if (get_random_float() < RussianRoulette) {
        auto w_i = curr_pos.m->sample(ray.direction, curr_pos.normal);
        Ray new_ray{curr_pos.coords, w_i, 0};
        Intersection new_inter = intersect(new_ray);
        if (new_inter.happened) {
            if (!new_inter.m->hasEmission()) {
                auto f_r = curr_pos.m->eval(new_ray.direction, -ray.direction, curr_pos.normal);
                auto cos_theta = std::abs(dotProduct(new_ray.direction, curr_pos.normal));
                auto curr_pdf = curr_pos.m->pdf(w_i, -ray.direction, curr_pos.normal);
                l_indir = castRay(new_ray, depth + 1) * f_r * cos_theta / std::max(curr_pdf, EPSILON) / RussianRoulette;
            }
        }
    }
    return l_dir + l_indir;
}

bool Scene::rayBlocked(const Ray& ray, const Intersection& curr_pos, const Intersection& sample_pos) const {
    if (dotProduct(ray.direction, curr_pos.normal) < 0 || dotProduct(ray.direction, sample_pos.normal) > 0) {
        // The light cannot reach the surface
        return true;
    }
    // TODO: 判断路径中是否有其他物体遮挡
    auto res = intersect(ray);
    auto distance = (sample_pos.coords - curr_pos.coords).norm();
    return res.distance < distance - shadowEpsilon;
}
