#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h> // VoxelGrid filtresi için gerekli başlık

class ObstacleFilterNode : public rclcpp::Node
{
public:
    ObstacleFilterNode() : Node("pointcloud_filter_node") // Düğüm adını daha genel yapalım
    {
        pointcloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/stereo_node/points", 10,
            std::bind(&ObstacleFilterNode::pointcloud_callback, this, std::placeholders::_1));

        filtered_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/obstacles/detected_and_downsampled_obstacles", 10); // Çıkış topik adını değiştirelim
    }

private:
    void pointcloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        // 1. ROS mesajını PCL PointCloud'a dönüştür
        pcl::PointCloud<pcl::PointXYZ>::Ptr input_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *input_cloud);

        // 2. Passthrough Filtresi (Z ekseni)
        pcl::PassThrough<pcl::PointXYZ> pass;
        pass.setInputCloud(input_cloud);
        pass.setFilterFieldName("z");
        // Minimum ve maksimum yükseklik eşiklerini ayarlayın
        // Örn: robotunuzun altından geçmeyecek engeller (örneğin 0.02m yerden yükseklik)
        // ve 1.5m'ye kadar olan yükseklikteki engeller (masa, kapı çerçevesi vb.)
        pass.setFilterLimits(0.02, 1.5);

        // Robotun kendi yüksekliğini dikkate alarak alt eşiği ayarlamak daha mantıklı.
        // Örneğin, robotunuzun yüksekliği 0.3m ise, 0.35m'den yüksek engelleri algılamak isteyebilirsiniz.
        // pass.setFilterLimits(0.35, 1.5); // Robotun üstünden geçmesi zor olan engeller için

        pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_by_z_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pass.filter(*filtered_by_z_cloud);

        // 3. VoxelGrid Filtresi (Downsampling)
        pcl::VoxelGrid<pcl::PointXYZ> vg;
        vg.setInputCloud(filtered_by_z_cloud); // Passthrough filtreden gelen çıktıyı kullan
        // Voxel boyutunu ayarlayın. Bu değer ne kadar büyük olursa, nokta bulutu o kadar seyrek olur.
        // Küçük bir değer (örneğin 0.02m) daha yoğun bir bulut, büyük bir değer (örneğin 0.1m) daha seyrek bir bulut verir.
        vg.setLeafSize(0.05f, 0.05f, 0.05f); // 5 cm'lik küplerde noktaları grupla
        
        pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        vg.filter(*downsampled_cloud);

        // 4. Filtrelenmiş ve örneklenmiş PointCloud'u ROS mesajına dönüştür ve yayınla
        sensor_msgs::msg::PointCloud2 output;
        pcl::toROSMsg(*downsampled_cloud, output);
        output.header = msg->header; // Orijinal zaman damgasını ve çerçeveyi koru
        filtered_pub_->publish(output);
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr filtered_pub_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ObstacleFilterNode>());
    rclcpp::shutdown();
    return 0;
}