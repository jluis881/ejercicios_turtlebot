#include <ros/ros.h>
#include <cmath>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>
#include <tf/tf.h>
#include <ejercicios_turtlebot/AvanzaDist.h>
#include <ejercicios_turtlebot/GiraAng.h>

int main (int argc, char** argv){
 ros::init(argc,argv,"realizar_poligono");
 ros::NodeHandle nh;
 ros::ServiceClient client_dist = nh.serviceClient<ejercicios_turtlebot::AvanzaDist>("avanza_dist_server");
 ros::ServiceClient client_ang = nh.serviceClient<ejercicios_turtlebot::GiraAng>("gira_ang_server");
 
 int n = 0;
 double dist_obj = 0.0;
 double ang_obj = 0.0;
 ejercicios_turtlebot::AvanzaDist srv_dist;
 ejercicios_turtlebot::GiraAng srv_ang;
 
 std::cout<<"Ingresa el poligono que deseas dibujar: ";
 std::cin>>n;
 std::cout<<"Ingresa el lado del poligono en metros: ";
 std::cin>>dist_obj;
 ang_obj = (2*M_PI/n)*180/M_PI;
 
 srv_dist.request.longitud = dist_obj;
 srv_ang.request.angulo = ang_obj;
 for(int i=0;i<n;i++){
  if (client_dist.call(srv_dist)){
    ROS_INFO_STREAM("Avance terminado: "<<(long int)srv_dist.response.estado_avanzar);
  }
  else{
    ROS_ERROR("Fallo al llamar al servicio avanzar.");
    return 1;
  }
  
  if (client_ang.call(srv_ang)){
    ROS_INFO_STREAM("Giro terminado: "<<(long int)srv_ang.response.estado_girar);
  }
  else{
    ROS_ERROR("Fallo al llamar al servicio girar.");
    return 1;
  }
 }
 return 0;
}
