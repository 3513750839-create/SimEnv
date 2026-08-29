#include "path_searching/dyn_a_star.h"
#include <algorithm>
#include <cmath>

using namespace std;
using namespace Eigen;

AStar::~AStar()
{
    for (int i = 0; i < POOL_SIZE_(0); i++)
        for (int j = 0; j < POOL_SIZE_(1); j++)
            for (int k = 0; k < POOL_SIZE_(2); k++)
                delete GridNodeMap_[i][j][k];
}

void AStar::initGridMap(GridMap::Ptr occ_map,
                        const Eigen::Vector3i pool_size,
                        const double soft_inflation_weight,
                        const double soft_inflation_block_threshold,
                        const double turning_weight,
                        const bool strict_soft_avoidance,
                        const bool allow_soft_relaxation)
{
    POOL_SIZE_ = pool_size;
    CENTER_IDX_ = pool_size / 2;

    GridNodeMap_ = new GridNodePtr **[POOL_SIZE_(0)];
    for (int i = 0; i < POOL_SIZE_(0); i++)
    {
        GridNodeMap_[i] = new GridNodePtr *[POOL_SIZE_(1)];
        for (int j = 0; j < POOL_SIZE_(1); j++)
        {
            GridNodeMap_[i][j] = new GridNodePtr[POOL_SIZE_(2)];
            for (int k = 0; k < POOL_SIZE_(2); k++)
            {
                GridNodeMap_[i][j][k] = new GridNode;
            }
        }
    }

    grid_map_ = occ_map;
    soft_inflation_weight_ = std::max(0.0, soft_inflation_weight);
    soft_inflation_block_threshold_ = std::max(
        0.0, std::min(1.0, soft_inflation_block_threshold));
    turning_weight_ = std::max(0.0, turning_weight);
    strict_soft_avoidance_ = strict_soft_avoidance;
    allow_soft_relaxation_ = allow_soft_relaxation;
}

double AStar::getDiagHeu(GridNodePtr node1, GridNodePtr node2)
{
    double dx = abs(node1->index(0) - node2->index(0));
    double dy = abs(node1->index(1) - node2->index(1));
    double dz = abs(node1->index(2) - node2->index(2));

    double h = 0.0;
    int diag = min(min(dx, dy), dz);
    dx -= diag;
    dy -= diag;
    dz -= diag;

    if (dx == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dy, dz) + 1.0 * abs(dy - dz);
    }
    if (dy == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dz) + 1.0 * abs(dx - dz);
    }
    if (dz == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dy) + 1.0 * abs(dx - dy);
    }
    return h;
}

double AStar::getManhHeu(GridNodePtr node1, GridNodePtr node2)
{
    double dx = abs(node1->index(0) - node2->index(0));
    double dy = abs(node1->index(1) - node2->index(1));
    double dz = abs(node1->index(2) - node2->index(2));

    return dx + dy + dz;
}

double AStar::getEuclHeu(GridNodePtr node1, GridNodePtr node2)
{
    return (node2->index - node1->index).norm();
}

vector<GridNodePtr> AStar::retrievePath(GridNodePtr current)
{
    vector<GridNodePtr> path;
    path.push_back(current);

    while (current->cameFrom != NULL)
    {
        current = current->cameFrom;
        path.push_back(current);
    }

    return path;
}

bool AStar::ConvertToIndexAndAdjustStartEndPoints(Vector3d start_pt, Vector3d end_pt, Vector3i &start_idx, Vector3i &end_idx)
{
    if (!Coord2Index(start_pt, start_idx) || !Coord2Index(end_pt, end_idx))
        return false;

    Eigen::Vector3d start_to_end = end_pt - start_pt;
    if (start_to_end.norm() < 1e-6)
        return false;
    const double path_yaw = std::atan2(start_to_end(1), start_to_end(0));
    start_to_end.normalize();

    int occ = checkOccupancy(Index2Coord(start_idx), path_yaw);
    if (occ)
    {
        //ROS_WARN("Start point is insdide an obstacle.");
        do
        {
            start_pt -= start_to_end * step_size_;
            if (!Coord2Index(start_pt, start_idx))
                return false;

            occ = checkOccupancy(Index2Coord(start_idx), path_yaw);
            if (occ == -1)
            {
                ROS_WARN("[Astar] Start point outside the map region.");
                return false;
            }
        } while (occ);
    }

    occ = checkOccupancy(Index2Coord(end_idx), path_yaw);
    if (occ)
    {
        //ROS_WARN("End point is insdide an obstacle.");
        do
        {
            end_pt += start_to_end * step_size_;
            if (!Coord2Index(end_pt, end_idx))
                return false;

            occ = checkOccupancy(Index2Coord(end_idx), path_yaw);
            if (occ == -1)
            {
                ROS_WARN("[Astar] End point outside the map region.");
                return false;
            }
        } while (occ);
    }

    return true;
}

ASTAR_RET AStar::AstarSearch(const double step_size, Vector3d start_pt, Vector3d end_pt)
{
    step_size_ = step_size;
    inv_step_size_ = 1 / step_size;
    center_ = (start_pt + end_pt) / 2;

    Vector3i start_idx, end_idx;
    if (!ConvertToIndexAndAdjustStartEndPoints(start_pt, end_pt, start_idx, end_idx))
    {
        ROS_ERROR("Unable to handle the initial or end point, force return!");
        return ASTAR_RET::INIT_ERR;
    }

    const Eigen::Vector3d search_start = Index2Coord(start_idx);
    const Eigen::Vector3d search_end = Index2Coord(end_idx);
    const Eigen::Vector2d search_start_xy = search_start.head<2>();
    const Eigen::Vector2d search_xy_delta = search_end.head<2>() - search_start_xy;
    const double search_xy_len2 = search_xy_delta.squaredNorm();

    auto interpolateZIndexOnSearchPlane = [&](const int x_idx, const int y_idx) -> int {
        if (search_xy_len2 < 1e-8)
            return start_idx(2);

        Eigen::Vector3i sample_idx(x_idx, y_idx, start_idx(2));
        const Eigen::Vector2d sample_xy = Index2Coord(sample_idx).head<2>();
        double ratio = (sample_xy - search_start_xy).dot(search_xy_delta) / search_xy_len2;
        ratio = std::max(0.0, std::min(1.0, ratio));

        const double z = search_start(2) + ratio * (search_end(2) - search_start(2));
        return static_cast<int>((z - center_(2)) * inv_step_size_ + 0.5) + CENTER_IDX_(2);
    };

    // if ( start_pt(0) > -1 && start_pt(0) < 0 )
    //     cout << "start_pt=" << start_pt.transpose() << " end_pt=" << end_pt.transpose() << endl;

    const double path_yaw = std::atan2(search_xy_delta.y(), search_xy_delta.x());

    auto run_search = [&](const bool enforce_soft_barrier) -> ASTAR_RET
    {
        const ros::Time time_1 = ros::Time::now();
        ++rounds_;
        gridPath_.clear();

        GridNodePtr startPtr = GridNodeMap_[start_idx(0)][start_idx(1)][start_idx(2)];
        GridNodePtr endPtr = GridNodeMap_[end_idx(0)][end_idx(1)][end_idx(2)];

        std::priority_queue<OpenSetEntry, std::vector<OpenSetEntry>, NodeComparator> empty;
        openSet_.swap(empty);

        endPtr->index = end_idx;
        startPtr->index = start_idx;
        startPtr->rounds = rounds_;
        startPtr->gScore = 0.0;
        startPtr->fScore = getHeu(startPtr, endPtr);
        startPtr->state = GridNode::OPENSET;
        startPtr->cameFrom = NULL;
        openSet_.push({startPtr->fScore, startPtr});

        int num_iter = 0;
        while (!openSet_.empty())
        {
            ++num_iter;
            const OpenSetEntry entry = openSet_.top();
            openSet_.pop();
            GridNodePtr current = entry.node;

            // A node may be queued more than once after a decrease-key.  The
            // score snapshot makes stale entries harmless and keeps the
            // priority queue mathematically valid.
            if (current == NULL || current->rounds != rounds_ ||
                current->state == GridNode::CLOSEDSET ||
                entry.f_score > current->fScore + 1e-9)
                continue;

            if ((current->index - endPtr->index).squaredNorm() == 0)
            {
                gridPath_ = retrievePath(current);
                return ASTAR_RET::SUCCESS;
            }
            current->state = GridNode::CLOSEDSET;

            for (int dx = -1; dx <= 1; ++dx)
                for (int dy = -1; dy <= 1; ++dy)
                {
                    if (dx == 0 && dy == 0)
                        continue;

                    Vector3i neighborIdx;
                    neighborIdx(0) = current->index(0) + dx;
                    neighborIdx(1) = current->index(1) + dy;
                    neighborIdx(2) = interpolateZIndexOnSearchPlane(
                        neighborIdx(0), neighborIdx(1));

                    if (neighborIdx(0) < 1 || neighborIdx(0) >= POOL_SIZE_(0) - 1 ||
                        neighborIdx(1) < 1 || neighborIdx(1) >= POOL_SIZE_(1) - 1 ||
                        neighborIdx(2) < 1 || neighborIdx(2) >= POOL_SIZE_(2) - 1)
                        continue;

                    GridNodePtr neighborPtr =
                        GridNodeMap_[neighborIdx(0)][neighborIdx(1)][neighborIdx(2)];
                    neighborPtr->index = neighborIdx;
                    const bool flag_explored = neighborPtr->rounds == rounds_;
                    if (flag_explored && neighborPtr->state == GridNode::CLOSEDSET)
                        continue;

                    const double neighbor_yaw = std::atan2(
                        static_cast<double>(dy), static_cast<double>(dx));
                    const Eigen::Vector3d neighbor_position = Index2Coord(neighborIdx);
                    if (checkOccupancy(neighbor_position, neighbor_yaw))
                        continue;

                    const double soft_cost = grid_map_->getSoftInflationCost(
                        neighbor_position, neighbor_yaw);
                    if (enforce_soft_barrier &&
                        soft_cost > soft_inflation_block_threshold_ &&
                        (neighborIdx - end_idx).squaredNorm() != 0)
                    {
                        // If replanning starts inside the soft band, allow
                        // motion which does not move deeper into it.  Once the
                        // path has escaped, normal soft cells are forbidden.
                        const double current_yaw = current->cameFrom != NULL
                            ? std::atan2(
                                  static_cast<double>(current->index(1) - current->cameFrom->index(1)),
                                  static_cast<double>(current->index(0) - current->cameFrom->index(0)))
                            : path_yaw;
                        const double current_soft_cost =
                            grid_map_->getSoftInflationCost(
                                Index2Coord(current->index), current_yaw);
                        const bool escaping_start_band =
                            current_soft_cost > soft_inflation_block_threshold_ &&
                            soft_cost <= current_soft_cost + 1e-6;
                        if (!escaping_start_band)
                            continue;
                    }

                    const int dz = neighborIdx(2) - current->index(2);
                    const double static_cost = std::sqrt(
                        static_cast<double>(dx * dx + dy * dy + dz * dz));
                    double turn_cost = 0.0;
                    if (current->cameFrom != NULL && turning_weight_ > 0.0)
                    {
                        Eigen::Vector2d previous_step(
                            current->index(0) - current->cameFrom->index(0),
                            current->index(1) - current->cameFrom->index(1));
                        Eigen::Vector2d next_step(dx, dy);
                        if (previous_step.squaredNorm() > 0.0)
                        {
                            const double cosine = std::max(
                                -1.0, std::min(1.0,
                                previous_step.normalized().dot(next_step.normalized())));
                            turn_cost = turning_weight_ * (1.0 - cosine);
                        }
                    }

                    const double tentative_gScore = current->gScore +
                        static_cost *
                            (1.0 + soft_inflation_weight_ * soft_cost) +
                        turn_cost;

                    if (!flag_explored || tentative_gScore < neighborPtr->gScore)
                    {
                        neighborPtr->rounds = rounds_;
                        neighborPtr->state = GridNode::OPENSET;
                        neighborPtr->cameFrom = current;
                        neighborPtr->gScore = tentative_gScore;
                        neighborPtr->fScore = tentative_gScore +
                                              getHeu(neighborPtr, endPtr);
                        openSet_.push({neighborPtr->fScore, neighborPtr});
                    }
                }

            if ((ros::Time::now() - time_1).toSec() > 0.2)
            {
                ROS_WARN("[Astar] search exceeded 0.2 seconds (%s soft barrier).",
                         enforce_soft_barrier ? "with" : "without");
                return ASTAR_RET::SEARCH_ERR;
            }
        }

        ROS_WARN("[Astar] open set exhausted (%s soft barrier), iter=%d.",
                 enforce_soft_barrier ? "with" : "without", num_iter);
        return ASTAR_RET::SEARCH_ERR;
    };

    last_search_used_soft_relaxation_ = false;
    if (strict_soft_avoidance_)
    {
        const ASTAR_RET strict_result = run_search(true);
        if (strict_result == ASTAR_RET::SUCCESS)
            return strict_result;
        if (!allow_soft_relaxation_)
            return strict_result;

        ROS_WARN("[Astar] no route outside the soft inflation band; retry with weighted soft cost.");
        last_search_used_soft_relaxation_ = true;
    }

    return run_search(false);
}

vector<Vector3d> AStar::getPath()
{
    vector<Vector3d> path;

    for (auto ptr : gridPath_)
        path.push_back(Index2Coord(ptr->index));

    reverse(path.begin(), path.end());
    return path;
}
