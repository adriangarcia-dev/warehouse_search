#include <rclcpp/rclcpp.hpp> 
#include <navigation/navigation.hpp>

class WarehouseNav : public rclcpp::Node {
    // rclcpp::Publisher<???>::SharedPtr pub; 
    // rclcpp::Rate::SharedPtr rate; 
public:
    WarehouseNav() : Node("warehousenav"){
        // pub = this->create_publisher< ??? > //The type should be whats being published (if needed?)   

    }
    void run(){

    }
};

int main(int argc, char** argv){

    rclcpp::init(argc, argv);
    WarehouseNav node;
    
    rclcpp::shutdown();
    return 0;
}