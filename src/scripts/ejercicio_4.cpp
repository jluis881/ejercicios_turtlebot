#include <ros/ros.h>
#include <cmath>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>
#include <tf/tf.h>
#include <ejercicios_turtlebot/AvanzaDist.h>
#include <ejercicios_turtlebot/GiraAng.h>

int main (int argc, char** argv){
 ros::init(argc,argv,"avanzar_girar");
 ros::NodeHandle nh;
 ros::ServiceClient client_dist = nh.serviceClient<ejercicios_turtlebot::AvanzaDist>("avanza_dist_server");
 ros::ServiceClient client_ang = nh.serviceClient<ejercicios_turtlebot::GiraAng>("gira_ang_server");
 
 int opcion = 0;
 double dist_obj = 0.0;
 double ang_obj = 0.0;
 
 while(ros::ok()&&(opcion!=1&&opcion!=2&&opcion!=3)){
  std::cout<<"1. Para avanzar ingresa 1.\n2. Para girar ingresa 2.\n3. Para salir ingresa 3."<<std::endl;
  std::cin>>opcion;
  if(opcion!=1&&opcion!=2&&opcion!=3)
   std::cout<<"Ingresaste una opcion incorrecta."<<std::endl;
 }
 
 if(opcion==3)
  ROS_INFO("Saliendo...");
 if(opcion==1){
  std::cout<<"Ingresa la distancia que desea avanzar en metros: ";
  std::cin>>dist_obj;
 
  ejercicios_turtlebot::AvanzaDist srv_dist;
  srv_dist.request.longitud = dist_obj;
  if (client_dist.call(srv_dist)){
    ROS_INFO_STREAM("Avance terminado: "<<(long int)srv_dist.response.estado_avanzar);
  }
  else{
    ROS_ERROR("Fallo al llamar al servicio.");
    return 1;
  }
 } 
 else if(opcion==2){
  std::cout<<"Ingresa el angulo en grados sexagesimales que desea girar: ";
  std::cin>>ang_obj;
 
  ejercicios_turtlebot::GiraAng srv_ang;
  srv_ang.request.angulo = ang_obj;
  if (client_ang.call(srv_ang)){
    ROS_INFO_STREAM("Giro terminado: "<<(long int)srv_ang.response.estado_girar);
  }
  else{
    ROS_ERROR("Fallo al llamar al servicio.");
    return 1;
  }  
 }
 
 return 0;
}
