/*
    FILE: dbscan.cpp
    ------------------
    helper class function definitions for dbscan
*/
#include <onboard_detector/dbscan.h>
#include <iostream>
#include <nanoflann.hpp>
#include <vector>
#include <utility>

using std::vector;
using std::pair;

namespace onboardDetector
{

int DBSCAN::run()
{
    int clusterID = 1;
    vector<Point>::iterator iter;

    for (iter = m_points.begin(); iter != m_points.end(); ++iter)
    {
        if (iter->clusterID == UNCLASSIFIED)
        {
            if (expandCluster(*iter, clusterID) != FAILURE)
            {
                clusterID += 1;
            }
        }
    }
    return SUCCESS;
}

int DBSCAN::expandCluster(Point point, int clusterID)
{
    vector<int> clusterSeeds = calculateCluster(point);

    if (clusterSeeds.size() < m_minPoints)
    {
        point.clusterID = NOISE;
        return FAILURE;
    }

    int indexCorePoint = -1;
    for (size_t i = 0; i < clusterSeeds.size(); ++i)
    {
        int idx = clusterSeeds[i];
        m_points[idx].clusterID = clusterID;

        if (m_points[idx].x == point.x &&
            m_points[idx].y == point.y &&
            m_points[idx].z == point.z)
        {
            indexCorePoint = i;
        }
    }

    if (indexCorePoint >= 0)
        clusterSeeds.erase(clusterSeeds.begin() + indexCorePoint);

    for (size_t i = 0; i < clusterSeeds.size(); ++i)
    {
        vector<int> clusterNeighbors =
            calculateCluster(m_points[clusterSeeds[i]]);

        if (clusterNeighbors.size() >= m_minPoints)
        {
            for (int nIdx : clusterNeighbors)
            {
                if (m_points[nIdx].clusterID == UNCLASSIFIED ||
                    m_points[nIdx].clusterID == NOISE)
                {
                    if (m_points[nIdx].clusterID == UNCLASSIFIED)
                        clusterSeeds.push_back(nIdx);

                    m_points[nIdx].clusterID = clusterID;
                }
            }
        }
    }

    return SUCCESS;
}

vector<int> DBSCAN::calculateCluster(Point point)
{
    vector<nanoflann::ResultItem<unsigned int, float>> ret_matches;

    nanoflann::SearchParameters params;
    params.sorted = false;

    vector<int> clusterIndex;
    const float search_radius = m_epsilon;

    m_index->radiusSearch(
        &point.x,
        search_radius,
        ret_matches,
        params
    );

    for (const auto &match : ret_matches)
    {
        clusterIndex.push_back(static_cast<int>(match.first));
    }

    return clusterIndex;
}

} // namespace onboardDetector
