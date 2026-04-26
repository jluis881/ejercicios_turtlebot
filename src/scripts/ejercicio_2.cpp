#include <ros/ros.h>
#include <cmath>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>
#include <tf/tf.h>

double posicion_x_ini=0.0, posicion_y_ini=0.0;
double posicion_x_actual=0.0, posicion_y_actual=0.0;
double kp_lin = 1.0;
double tolerancia_lin = 0.01;
double tolerancia_lin_ramp = 0.1;
double vel_lin_max = 0.25;
double vel_lin_min = 0.05;
double dist_obj = 0.0; //distancia que se quiere avanzar.
bool inicializado = false;

void odomCallback(const nav_msgs::Odometry::ConstPtr& msg){
 posicion_x_actual = msg->pose.pose.position.x;
 posicion_y_actual = msg->pose.pose.position.y;

 if (!inicializado){
  inicializado = true;
  posicion_x_ini = posicion_x_actual;
  posicion_y_ini = posicion_y_actual;
 }
}


int main (int argc, char** argv){
 ros::init(argc,argv,"avanzar_dist");
 ros::NodeHandle nh;
 ros::Publisher pb = nh.advertise<geometry_msgs::Twist>("/cmd_vel",10);
 ros::Subscriber sub = nh.subscribe("/odom",10,odomCallback);
 geometry_msgs::Twist msg;

 ros::Rate rate(30);
 while(ros::ok() && !inicializado){
  ros::spinOnce();
  rate.sleep();
 }
 
 std::cout<<"Ingresa la distancia que desea avanzar en metros: ";
 std::cin>>dist_obj;
 
 while(ros::ok()){
  double avance_lin = std::sqrt(std::pow(posicion_x_actual - posicion_x_ini, 2) + std::pow(posicion_y_actual - posicion_y_ini, 2));
  double error_lin = dist_obj - avance_lin;
  if(error_lin >= tolerancia_lin)
   msg.linear.x = kp_lin * error_lin;
  else
   break;
  if(msg.linear.x < vel_lin_min)
   msg.linear.x = vel_lin_min;
  else if(msg.linear.x > vel_lin_max)
   msg.linear.x = vel_lin_max;
  
  msg.angular.z = 0.0;
  pb.publish(msg);
  ros::spinOnce();
  rate.sleep();
 }

 msg.linear.x = 0;
 msg.angular.z = 0;
 pb.publish(msg);
 ROS_INFO_STREAM("Avance completado.");
 return 0;
}
