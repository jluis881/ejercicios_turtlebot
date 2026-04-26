#include <ros/ros.h>
#include <cmath>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>
#include <tf/tf.h>
#include <ejercicios_turtlebot/GiraAng.h>

ros::Publisher pb;

double yaw_actual = 0.0;
bool inicializado = false;
double error_final = 0.01;
double vel = 0.5;
double vel_max = 1.0;
double tolerancia = 0.01;
double kp = 1.1;
double ang_obj;

void gira_angulo(){
 double yaw_inicial = yaw_actual;
 double angulo_objetivo = yaw_inicial + ang_obj*M_PI/180;
 angulo_objetivo = atan2(sin(angulo_objetivo), cos(angulo_objetivo));
 geometry_msgs::Twist msg;

 ros::Rate rate(30);
 while(ros::ok()){
  double error = angulo_objetivo - yaw_actual;
  error = atan2(sin(error),cos(error));
  if(fabs(error)>tolerancia)
   msg.angular.z = kp*error;
  else
   break;
  if(fabs(error)<0.1)
   vel = 0.8*fabs(error);
  if (msg.angular.z > vel_max)
   msg.angular.z = vel_max;
  else if(msg.angular.z < -vel_max)
   msg.angular.z = -vel_max;
  msg.linear.x = 0;
  pb.publish(msg);
  ros::spinOnce();
  rate.sleep();
 }

 msg.linear.x = 0;
 msg.angular.z = 0;
 pb.publish(msg);
}

void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
 tf::Quaternion q(
  msg->pose.pose.orientation.x,
  msg->pose.pose.orientation.y,
  msg->pose.pose.orientation.z,
  msg->pose.pose.orientation.w
 );
 double roll, pitch;
 tf::Matrix3x3(q).getRPY(roll, pitch, yaw_actual);
 if (!inicializado) {
  inicializado = true;
 }
}


bool girar(ejercicios_turtlebot::GiraAng::Request &req,
         ejercicios_turtlebot::GiraAng::Response &res)
{
  ros::Rate rate(30);
  inicializado = false;
  while(ros::ok() && !inicializado){
   ros::spinOnce();
   rate.sleep();
  }
  ang_obj = req.angulo;
  gira_angulo();
  res.estado_girar = true;
  return true;
}

int main (int argc, char** argv){
 ros::init(argc,argv,"girar_ang_nodo_server");
 ros::NodeHandle nh;
 ros::ServiceServer service = nh.advertiseService("gira_ang_server",girar);
 
 pb = nh.advertise<geometry_msgs::Twist>("/cmd_vel",10);
 ros::Subscriber sub = nh.subscribe("/odom",10,odomCallback);
 ros::Rate rate(30);
 while(ros::ok() && !inicializado){
  ros::spinOnce();
  rate.sleep();
 }
 
 ROS_INFO("Listo para girar");
 ros::spin();
 return 0;
}
