#!/usr/bin/env python3
import rospy
from visualization_msgs.msg import Marker, MarkerArray

def publish_grid_indices():
    rospy.init_node('grid_indexer_rviz')
    # Publish to the /grid_indices topic
    marker_pub = rospy.Publisher('/grid_indices', MarkerArray, queue_size=10)
    rate = rospy.Rate(1) # Publish at 1 Hz

    cell_size = 0.3
    grid_size = 10

    while not rospy.is_shutdown():
        marker_array = MarkerArray()
        id_counter = 0

        for i in range(grid_size):
            for j in range(grid_size):
                marker = Marker()
                # Frame ID set to 'map' which is standard for navigation
                marker.header.frame_id = "map"
                marker.header.stamp = rospy.Time.now()
                marker.ns = "grid_indices"
                marker.id = id_counter
                marker.type = Marker.TEXT_VIEW_FACING
                marker.action = Marker.ADD
                
                # Calculate the center of cell [i, j]
                marker.pose.position.x = (i * cell_size) + (cell_size / 2.0)
                marker.pose.position.y = (j * cell_size) + (cell_size / 2.0)
                marker.pose.position.z = 0.05 # Slightly above the floor
                
                marker.pose.orientation.w = 1.0
                
                # Height of the text
                marker.scale.z = 0.06 
                
                # Yellow text color (R+G = Yellow)
                marker.color.a = 1.0 # Opacity
                marker.color.r = 1.0
                marker.color.g = 1.0
                marker.color.b = 0.0 
                
                # The text to display
                marker.text = f"[{i},{j}]"
                
                marker_array.markers.append(marker)
                id_counter += 1
        
        marker_pub.publish(marker_array)
        rate.sleep()

if __name__ == '__main__':
    try:
        publish_grid_indices()
    except rospy.ROSInterruptException:
        pass