#include <mutex>
#include <queue>
#include <string>
#include <vector>

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include "modules/localization/msf/common/io/pcl_point_types.h"

namespace apollo {
namespace localization {
namespace msf {
namespace velodyne {

/* begin-add struct PointXYZI-zhangyu-20260507 */
struct PointXYZI {
  PCL_ADD_POINT4D
  unsigned char intensity;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW  // make sure our new allocators are aligned
} EIGEN_ALIGN16;  // enforce SSE padding for correct memory alignment
/* end-add struct PointXYZI-zhangyu-20260507 */

}  // namespace velodyne
}  // namespace msf
}  // namespace localization
}  // namespace apollo

/* begin-add struct PointXYZI-zhangyu-20260507 */
POINT_CLOUD_REGISTER_POINT_STRUCT(
    apollo::localization::msf::velodyne::PointXYZI,
    (float, x, x)(float, y, y)(float, z, z)(std::uint8_t, intensity,
                                            intensity))
/* end-add struct PointXYZI-zhangyu-20260507 */


static const std::size_t BUFFER_SIZE = 20;

// using Point = pcl::PointXYZI;
using Point = apollo::localization::msf::velodyne::PointXYZI;
using PointCloud = pcl::PointCloud<Point>;
using PointCloudPtr = pcl::PointCloud<Point>::Ptr;
using PointCloudConstPtr = const pcl::PointCloud<Point>::Ptr;

using PointXYZIT = apollo::localization::msf::velodyne::PointXYZIT;
using PointXYZITCloud = pcl::PointCloud<PointXYZIT>;
using PointXYZITCloudPtr = pcl::PointCloud<PointXYZIT>::Ptr;
using PointXYZITCloudConstPtr = const pcl::PointCloud<PointXYZIT>::Ptr;

class AsyncBuffer {
 public:
  explicit AsyncBuffer(const std::vector<std::string>& file_paths) : 
      total_size_(file_paths.size()), file_paths_(file_paths) {}

  void Init();

  PointCloudPtr Get();

  bool IsEnd();

 private:
  std::size_t Size();

  bool Empty();

  std::mutex mutex_;
  uint32_t index_ = 0;
  std::size_t total_size_;

  std::queue<PointCloudPtr> buffer_;
  std::vector<std::string> file_paths_;
};
