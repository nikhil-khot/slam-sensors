cmake_minimum_required(VERSION 3.8)
project(tb3_slam_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch worlds config rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/odom_to_tf.py scripts/route_follower.py scripts/random_movers.py
        DESTINATION lib/${PROJECT_NAME})

ament_package()
