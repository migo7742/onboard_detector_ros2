#ifndef DBSCAN_H
#define DBSCAN_H

#include <nanoflann.hpp>
#include <vector>
#include <cmath>
#include <memory>   // ✅ REQUIRED for shared_ptr

#define UNCLASSIFIED -1
#define CORE_POINT 1
#define BORDER_POINT 2
#define NOISE -2
#define SUCCESS 0
#define FAILURE -3

namespace onboardDetector
{
    // ---------------- Point definition ----------------
    struct Point
    {
        float x, y, z;
        int clusterID;
    };

    // ---------------- Point cloud wrapper ----------------
    struct PointCloud
{
    std::vector<onboardDetector::Point> pts;

    inline size_t kdtree_get_point_count() const
    {
        return pts.size();
    }

    inline float kdtree_get_pt(const size_t idx, int dim) const
    {
        if (dim == 0) return pts[idx].x;
        else if (dim == 1) return pts[idx].y;
        else return pts[idx].z;
    }

    // ✅ ADD THIS (VERY IMPORTANT)
    template <class BBOX>
    bool kdtree_get_bbox(BBOX&) const
    {
        return false;  // nanoflann will compute bbox itself
    }
};


    // ---------------- DBSCAN class ----------------
    class DBSCAN
    {
    public:
        DBSCAN(unsigned int minPts, float eps, std::vector<Point> points)
        {
            m_minPoints = minPts;
            m_epsilon   = eps;
            m_points    = points;
            m_pointSize = points.size();

            m_cloud.pts = m_points;

            m_index = std::make_shared<KDTree>(
                3, m_cloud,
                nanoflann::KDTreeSingleIndexAdaptorParams(10)
            );
            m_index->buildIndex();
        }

        ~DBSCAN() = default;

        int run();
        int expandCluster(Point point, int clusterID);
        std::vector<int> calculateCluster(Point point);

        int getTotalPointSize() { return m_pointSize; }
        int getMinimumClusterSize() { return m_minPoints; }
        float getEpsilonSize() { return m_epsilon; }

    public:
        std::vector<Point> m_points;

    private:
        unsigned int m_pointSize;
        unsigned int m_minPoints;
        float m_epsilon;

        PointCloud m_cloud;

        // ✅ DEFINE THE TYPE ONCE
        using KDTree = nanoflann::KDTreeSingleIndexAdaptor<
            nanoflann::L2_Simple_Adaptor<float, PointCloud>,
            PointCloud,
            3
        >;

        // ✅ USE THE CORRECT TYPE
        std::shared_ptr<KDTree> m_index;
    };
}

#endif // DBSCAN_H
