#include <algorithm>
#include <cassert>
#include <limits>
#include "BVH.hpp"

BVHAccel::BVHAccel(std::vector<Object*> p, int maxPrimsInNode,
                   SplitMethod splitMethod)
    : maxPrimsInNode(std::min(255, maxPrimsInNode)), splitMethod(splitMethod),
      primitives(std::move(p))
{
    time_t start, stop;
    time(&start);
    if (primitives.empty())
        return;

    switch (splitMethod) {
    case SplitMethod::NAIVE:
        root = recursiveBuild(primitives);
        break;
    case SplitMethod::SAH:
        root = recursiveBuildSAH(primitives);
        break;
    }
    assert(root);

    time(&stop);
    double diff = difftime(stop, start);
    int hrs = (int)diff / 3600;
    int mins = ((int)diff / 60) - (hrs * 60);
    int secs = (int)diff - (hrs * 3600) - (mins * 60);

    printf(
        "\rBVH Generation complete: \nTime Taken: %i hrs, %i mins, %i secs\n\n",
        hrs, mins, secs);
}

BVHBuildNode* BVHAccel::recursiveBuild(std::vector<Object*> objects)
{
    BVHBuildNode* node = new BVHBuildNode();

    // Compute bounds of all primitives in BVH node
    Bounds3 bounds;
    for (int i = 0; i < objects.size(); ++i)
        bounds = Union(bounds, objects[i]->getBounds());
    if (objects.size() == 1) {
        // Create leaf _BVHBuildNode_
        node->bounds = objects[0]->getBounds();
        node->object = objects[0];
        node->left = nullptr;
        node->right = nullptr;
        return node;
    }
    else if (objects.size() == 2) {
        node->left = recursiveBuild(std::vector{objects[0]});
        node->right = recursiveBuild(std::vector{objects[1]});

        node->bounds = Union(node->left->bounds, node->right->bounds);
        return node;
    }
    else {
        Bounds3 centroidBounds;
        for (int i = 0; i < objects.size(); ++i)
            centroidBounds =
                Union(centroidBounds, objects[i]->getBounds().Centroid());
        int dim = centroidBounds.maxExtent();
        switch (dim) {
        case 0:
            std::sort(objects.begin(), objects.end(), [](auto f1, auto f2) {
                return f1->getBounds().Centroid().x <
                       f2->getBounds().Centroid().x;
            });
            break;
        case 1:
            std::sort(objects.begin(), objects.end(), [](auto f1, auto f2) {
                return f1->getBounds().Centroid().y <
                       f2->getBounds().Centroid().y;
            });
            break;
        case 2:
            std::sort(objects.begin(), objects.end(), [](auto f1, auto f2) {
                return f1->getBounds().Centroid().z <
                       f2->getBounds().Centroid().z;
            });
            break;
        }

        auto beginning = objects.begin();
        auto middling = objects.begin() + (objects.size() / 2);
        auto ending = objects.end();

        auto leftshapes = std::vector<Object*>(beginning, middling);
        auto rightshapes = std::vector<Object*>(middling, ending);

        assert(objects.size() == (leftshapes.size() + rightshapes.size()));

        node->left = recursiveBuild(leftshapes);
        node->right = recursiveBuild(rightshapes);

        node->bounds = Union(node->left->bounds, node->right->bounds);
    }

    return node;
}

BVHBuildNode* BVHAccel::recursiveBuildSAH(std::vector<Object*> objects)
{
    BVHBuildNode* node = new BVHBuildNode();

    if (objects.size() == 1) {
        // Create leaf _BVHBuildNode_
        node->bounds = objects[0]->getBounds();
        node->object = objects[0];
        node->left = nullptr;
        node->right = nullptr;
        return node;
    }
    else if (objects.size() == 2) {
        node->left = recursiveBuildSAH(std::vector{objects[0]});
        node->right = recursiveBuildSAH(std::vector{objects[1]});

        node->bounds = Union(node->left->bounds, node->right->bounds);
        return node;
    }
    else {
        // 首先对每一个物体都判断沿x, y, z轴切分的cost，然后在所有方案中取最小cost
        float min_cost = std::numeric_limits<float>::infinity();
        Object* target = nullptr;
        Vector3f split_cost;
        for (auto obj : objects) {
            Vector3f cost_curr = getSplitCosts(objects, obj);    // 返回分别沿x, y, z切分带来的cost
            float curr_min_cost = std::min(cost_curr.x, std::min(cost_curr.y, cost_curr.z));
            if (curr_min_cost < min_cost) {
                min_cost = curr_min_cost;
                target = obj;
                split_cost = std::move(cost_curr);
            }
        }
        // 现在target就是最小切分
        if (split_cost.x < split_cost.y && split_cost.x < split_cost.z) {
            // 沿x轴切分
            std::sort(objects.begin(), objects.end(), [](auto o1, auto o2) {
                return o1->getBounds().Centroid().x < o2->getBounds().Centroid().x;
            });
        } else if (split_cost.y < split_cost.z) {
            // 沿y轴切分
            std::sort(objects.begin(), objects.end(), [](auto o1, auto o2) {
                return o1->getBounds().Centroid().y < o2->getBounds().Centroid().y;
            });
        } else {
            // 沿z轴切分
            std::sort(objects.begin(), objects.end(), [](auto o1, auto o2) {
                return o1->getBounds().Centroid().z < o2->getBounds().Centroid().z;
            });
        }

        int count = 0;
        for (auto iter : objects) {
            if (iter == target) break;
            ++count;
        }

        if (count == 0 || count == objects.size() - 1) {
            std::cout << "Building BVH on " << objects.size() << " objects." << std::endl;
            node = recursiveBuild(objects);
        } else {
            std::cout << "left: " << count << ", right: " << objects.size() - count << std::endl;
            auto beginning = objects.begin();
            auto middling  = beginning + count;
            auto ending = objects.end();
            node->left = recursiveBuildSAH(std::vector<Object*>(beginning, middling));
            node->right = recursiveBuildSAH(std::vector<Object*>(middling, ending));
            node->bounds = Union(node->left->bounds, node->right->bounds);
        }
        return node;
    }
}

Vector3f BVHAccel::getSplitCosts(const std::vector<Object*>& objects, Object* target) {
    Vector3f res{0, 0, 0};
    std::vector<Object*> x_low, x_high, y_low, y_high, z_low, z_high;
    for (auto obj : objects) {
        if (obj->getBounds().Centroid().x < target->getBounds().Centroid().x) {
            x_low.push_back(obj);
        } else {
            x_high.push_back(obj);
        }

        if (obj->getBounds().Centroid().y < target->getBounds().Centroid().y) {
            y_low.push_back(obj);
        } else {
            y_high.push_back(obj);
        }

        if (obj->getBounds().Centroid().z < target->getBounds().Centroid().z) {
            z_low.push_back(obj);
        } else {
            z_high.push_back(obj);
        }
    }
    assert(x_low.size() + x_high.size() == objects.size());
    assert(y_low.size() + y_high.size() == objects.size());
    assert(z_low.size() + z_high.size() == objects.size());

    res.x = getCost(x_low, x_high);
    res.y = getCost(y_low, y_high);
    res.z = getCost(z_low, z_high);

    return res;
}

float BVHAccel::getCost(std::vector<Object*> low, std::vector<Object*> high) {
    // 如果low为空，会返回NaN，导致主函数中target可能为nullptr
    // 希望主函数无论如何要选择一个target
    // 那么返回一个足够大的值即可
    if (low.size() == 0) {
        return std::numeric_limits<float>::infinity() / 2;
    }
    Bounds3 low_bound, high_bound, parent_bound;
    for (auto obj : low) {
        low_bound = Union(low_bound, obj->getBounds());
    }
    for (auto obj : high) {
        high_bound = Union(high_bound, obj->getBounds());
    }

    parent_bound = Union(low_bound, high_bound);

    float denom = 1 / parent_bound.SurfaceArea();
    return (low.size() * low_bound.SurfaceArea() + high.size() * high_bound.SurfaceArea()) * denom;
}

Intersection BVHAccel::Intersect(const Ray& ray) const
{
    Intersection isect;
    if (!root)
        return isect;
    isect = BVHAccel::getIntersection(root, ray);
    return isect;
}

Intersection BVHAccel::getIntersection(BVHBuildNode* node, const Ray& ray) const
{
    // TODO Traverse the BVH to find intersection
    if (!node) {
      return {};
    }
    std::array<int, 3> dirIsNeg{ray.direction.x < 0, ray.direction.y < 0, ray.direction.z < 0};
    if (!node->bounds.IntersectP(ray, ray.direction_inv, dirIsNeg)) {
      return {};
    }
    // 和当前BVH节点包围盒相交
    if (!node->left && !node->right) {
      // 叶子节点
      Intersection res = node->object->getIntersection(ray);
      return res;
    }
    Intersection left_res = BVHAccel::getIntersection(node->left, ray);
    Intersection right_res = BVHAccel::getIntersection(node->right, ray);
    if (left_res.happened && right_res.happened) {
      return left_res.distance <= right_res.distance ? left_res : right_res;
    }
    return left_res.happened ? left_res : right_res;
}
