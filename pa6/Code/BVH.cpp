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
        // float min_cost = std::numeric_limits<float>::infinity();
        // Object* target = nullptr;
        // Vector3f split_cost;
        // for (auto obj : objects) {
        //     Vector3f cost_curr = getSplitCosts(objects, obj);    // 返回分别沿x, y, z切分带来的cost
        //     float curr_min_cost = std::min(cost_curr.x, std::min(cost_curr.y, cost_curr.z));
        //     if (curr_min_cost < min_cost) {
        //         min_cost = curr_min_cost;
        //         target = obj;
        //         split_cost = std::move(cost_curr);
        //     }
        // }
        auto [split_cost, boundaries] = getSplitCosts_Binned(objects);
        if (std::min(split_cost.x, std::min(split_cost.y, split_cost.z)) >= std::numeric_limits<float>::infinity()) {
            std::cout << "Building BVH on " << objects.size() << " objects." << std::endl;
            delete node;
            return recursiveBuild(objects);
        }
        // if (!target) {
        //     std::cout << "Building BVH on " << objects.size() << " objects." << std::endl;
        //     delete node;
        //     return recursiveBuild(objects);
        // }
        // // 现在target就是最小切分
        int axis = -1;
        if (split_cost.x < split_cost.y && split_cost.x < split_cost.z) {
            // 沿x轴切分
            axis = 0;
        } else if (split_cost.y < split_cost.z) {
            // 沿y轴切分
            axis = 1;
        } else {
            // 沿z轴切分
            axis = 2;
        }

        const float boundary = boundaries[axis];
        auto beginning = objects.begin();
        auto ending = objects.end();
        auto middling = std::partition(beginning, ending, [axis, boundary](auto obj) {
            return obj->getBounds().Centroid()[axis] < boundary;
        });

        if (middling == beginning || middling == ending) {
            std::cout << "Building BVH on " << objects.size() << " objects." << std::endl;
            delete node;
            return recursiveBuild(objects);
        } else {
            std::cout << "Left: " << middling - beginning << ", Right: " << ending - middling << std::endl;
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

SplitResult BVHAccel::getSplitCosts_Binned(const std::vector<Object*>& objects) {
    Bounds3 bound;
    std::vector<Bin> x_bins(BIN_NUM);
    std::vector<Bin> y_bins(BIN_NUM);
    std::vector<Bin> z_bins(BIN_NUM);
    for (auto obj : objects) {
        bound = Union(bound, obj->getBounds());
    }

    for (auto obj : objects) {
        // rate = (x_curr - x_min) / (x_max - x_min); (0 -> 1)
        // bucket_index = rate * bucket_num;(0 -> bucket_num);
        // clamp to: 0 -> bucket_num - 1
        Vector3f curr_pos = obj->getBounds().Centroid();
        Vector3f denom = Vector3f{1 / (bound.pMax - bound.pMin).x, 1 / (bound.pMax - bound.pMin).y, 1 / (bound.pMax - bound.pMin).z};
        auto bin_indices = (curr_pos - bound.pMin) * denom * BIN_NUM;
        bin_indices.x = std::clamp((int)bin_indices.x, 0, BIN_NUM - 1);
        bin_indices.y = std::clamp((int)bin_indices.y, 0, BIN_NUM - 1);
        bin_indices.z = std::clamp((int)bin_indices.z, 0, BIN_NUM - 1);
        ++x_bins[bin_indices.x].count;
        ++y_bins[bin_indices.y].count;
        ++z_bins[bin_indices.z].count;

        x_bins[bin_indices.x].bound = Union(x_bins[bin_indices.x].bound, obj->getBounds());
        y_bins[bin_indices.y].bound = Union(y_bins[bin_indices.y].bound, obj->getBounds());
        z_bins[bin_indices.z].bound = Union(z_bins[bin_indices.z].bound, obj->getBounds());
    }

    // 制作前后缀数组
    std::vector<Bin> prefix_x(BIN_NUM), suffix_x(BIN_NUM);
    std::vector<Bin> prefix_y(BIN_NUM), suffix_y(BIN_NUM);
    std::vector<Bin> prefix_z(BIN_NUM), suffix_z(BIN_NUM);
    prefix_x[0] = x_bins[0];
    suffix_x[BIN_NUM - 1] = x_bins[BIN_NUM - 1];
    prefix_y[0] = y_bins[0];
    suffix_y[BIN_NUM - 1] = y_bins[BIN_NUM - 1];
    prefix_z[0] = z_bins[0];
    suffix_z[BIN_NUM - 1] = z_bins[BIN_NUM - 1];
    for (auto i = 1; i < BIN_NUM; ++i) {
        prefix_x[i].count = prefix_x[i - 1].count + x_bins[i].count;
        prefix_x[i].bound = Union(prefix_x[i - 1].bound, x_bins[i].bound);
        suffix_x[BIN_NUM - i - 1].count = suffix_x[BIN_NUM - i].count + x_bins[BIN_NUM - i - 1].count;
        suffix_x[BIN_NUM - i - 1].bound = Union(suffix_x[BIN_NUM - i].bound, x_bins[BIN_NUM - i - 1].bound);
        // TODO: y and z
        prefix_y[i].count = prefix_y[i - 1].count + y_bins[i].count;
        prefix_y[i].bound = Union(prefix_y[i - 1].bound, y_bins[i].bound);
        suffix_y[BIN_NUM - i - 1].count = suffix_y[BIN_NUM - i].count + y_bins[BIN_NUM - i - 1].count;
        suffix_y[BIN_NUM - i - 1].bound = Union(suffix_y[BIN_NUM - i].bound, y_bins[BIN_NUM - i - 1].bound);
        prefix_z[i].count = prefix_z[i - 1].count + z_bins[i].count;
        prefix_z[i].bound = Union(prefix_z[i - 1].bound, z_bins[i].bound);
        suffix_z[BIN_NUM - i - 1].count = suffix_z[BIN_NUM - i].count + z_bins[BIN_NUM - i - 1].count;
        suffix_z[BIN_NUM - i - 1].bound = Union(suffix_z[BIN_NUM - i].bound, z_bins[BIN_NUM - i - 1].bound);
    }

    // 寻找桶的划分位置
    float x_min_cost = std::numeric_limits<float>::infinity(), y_min_cost = x_min_cost, z_min_cost = x_min_cost;
    // 分割位置位于两桶之间
    float x_split_pos = 0, y_split_pos = 0, z_split_pos = 0;
    for (auto i = 0; i < BIN_NUM - 1; ++i) {
        auto curr_x_cost = prefix_x[i].count * prefix_x[i].bound.SurfaceArea() + suffix_x[i + 1].count * suffix_x[i + 1].bound.SurfaceArea();
        if (curr_x_cost < x_min_cost) {
            x_min_cost = curr_x_cost;
            x_split_pos = (i + 1) * (bound.pMax.x - bound.pMin.x) / (float)BIN_NUM + bound.pMin.x;
        }
        // TODO: y and z
        auto curr_y_cost = prefix_y[i].count * prefix_y[i].bound.SurfaceArea() + suffix_y[i + 1].count * suffix_y[i + 1].bound.SurfaceArea();
        if (curr_y_cost < y_min_cost) {
            y_min_cost = curr_y_cost;
            y_split_pos = (i + 1) * (bound.pMax.y - bound.pMin.y) / (float)BIN_NUM + bound.pMin.y;
        }
        auto curr_z_cost = prefix_z[i].count * prefix_z[i].bound.SurfaceArea() + suffix_z[i + 1].count * suffix_z[i + 1].bound.SurfaceArea();
        if (curr_z_cost < z_min_cost) {
            z_min_cost = curr_z_cost;
            z_split_pos = (i + 1) * (bound.pMax.z - bound.pMin.z) / (float)BIN_NUM + bound.pMin.z;
        }
    }

    return {{x_min_cost, y_min_cost, z_min_cost}, {x_split_pos, y_split_pos, z_split_pos}};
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
