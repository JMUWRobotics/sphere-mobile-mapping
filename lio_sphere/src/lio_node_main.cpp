/*
 * separate main function for lio_sphere nodelet to allow for standalone node execution without a nodelet manager
 */

#include "lio_node.hpp"

int main(int argc, char **argv)
{
    ros::init(argc, argv, "lio_node");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    LIONode node(nh, pnh);
    int spinner_threads = 3; // one per subscriber callback
    pnh.param("spinner_threads", spinner_threads, 3);
    ros::AsyncSpinner spinner(std::max(1, spinner_threads));
    ROS_INFO("Using async spinner with %d threads", std::max(1, spinner_threads));
    spinner.start();
    ros::waitForShutdown();
    return 0;
}