#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <geometry_msgs/Twist.h>
#include <cmath>
#include <nav_msgs/Odometry.h>
#include <tf/tf.h>

ros::Publisher pb_cmd;
bool obstaculo = false;
bool seguir_pared = false;
double yo = 0.0;
double xo = 0.0;
double y = 0.0;
double x = 0.0;
double yawo = 0.0;

int ang_frontal = 0;
int ang_izq_sup = 75;
int ang_izq = 90;
int ang_izq_inf = 105;
double dif_ang_izqs = 0.15;

double prev_time;
double integral = 0;

double dist_umbral = 0.35;
double dist_frontal = 5.0;
double dist_izq_sup = 5.0;
double dist_izq = 0.25;
double dist_izq_inf = 5.0;

double posicion_x_ini=0.0, posicion_y_ini=0.0;
double posicion_x_actual=0.0, posicion_y_actual=0.0;
double kp_giro = 2.5;
double kp_giro2 = 2.5;
double ki_giro = 0.5;
double tolerancia_lin = 0.01;
double tolerancia_lin_ramp = 0.1;
double vel_lin_max = 0.1;
double vel_lin = 0.075;
double vel_lin_min = 0.06; //0.025
double vel_ang_max = 2.0;
double vel_ang = 0.75;
double vel_ang_min = 0.5;
double dist_obj = 1.0;
bool inicializado = false;

double dist_obstaculo = 0.4;
double yaw_actual;
double kp_w = 1.0;
double tolerancia_w = 0.05;
double tolerancia_w_ramp = 0.09;

double redondea(double num, int decimales) {
 double factor = std::pow(10.0, decimales);
 return std::round(num*factor)/factor;
}

void sigue_pared(){
 geometry_msgs::Twist msg;
 double error_ang = 0;
 ros::Rate rate(30);
  if(fabs(dist_izq_sup - dist_izq_inf) < dif_ang_izqs ){
   ROS_INFO_STREAM("centro ejecutandose");
   error_ang = -dist_umbral + dist_izq;
   msg.angular.z = kp_giro * error_ang;
   if(msg.angular.z > vel_ang_max) msg.angular.z = vel_ang_max;
   if(msg.angular.z < -vel_ang_max) msg.angular.z = -vel_ang_max;
   if(msg.angular.z > 0 && msg.angular.z < 0.1) msg.angular.z = 0.1;
   if(msg.angular.z < 0 && msg.angular.z > -0.1) msg.angular.z = -0.1;
   if(fabs(msg.angular.z) > vel_ang)
    msg.linear.x = vel_lin_min;
   else
    msg.linear.x = vel_lin;
 }
  else{
   ROS_INFO_STREAM("lados ejecutandose");
   error_ang = dist_izq_sup - dist_izq_inf;
   msg.angular.z = kp_giro2 * error_ang;
   if(msg.angular.z > vel_ang_max) msg.angular.z = vel_ang_max;
   if(msg.angular.z < -vel_ang_max) msg.angular.z = -vel_ang_max;
   if(fabs(msg.angular.z) > vel_ang)
    msg.linear.x = vel_lin_min;
   else
    msg.linear.x = vel_lin;
  }
  ROS_INFO_STREAM("vel lineal: "<<msg.linear.x<<" vel angular: "<<msg.angular.z);
  pb_cmd.publish(msg);
  ros::spinOnce();
  rate.sleep();
}


double toma_distancia(const sensor_msgs::LaserScan::ConstPtr& msg, int ang_deg){
 int margen = 2;
 int size = msg->ranges.size();
 int count = 0;
 double sum = 0;
 int index;
 double dist;
 int index_centro;
 double ang_rad = ang_deg * M_PI / 180.0;
 if(ang_rad < msg->angle_min || ang_rad > msg->angle_max){
  return msg->range_max;
 }
 index_centro = std::round((ang_rad-msg->angle_min)/msg->angle_increment);
 
 for(int i = -margen; i <= margen; i++){
  index = index_centro + i;
  if(index < 0){
   index = index + size;
  }else if(index >= size){
    index = index - size;
    }
  dist = msg->ranges[index];
  if(!std::isinf(dist) && !std::isnan(dist)){
   sum = sum + dist;
   count++;
  }
 }
 if(count > 0)
  return sum / count;
 else
  return msg->range_max;
}

void avanzar(int longitud){
 geometry_msgs::Twist msg;
 if(longitud == 0){
  msg.angular.z = 0.0;
  msg.linear.x = vel_lin_max;
  pb_cmd.publish(msg);  
 }
}

void girar(int ang_giro_deg){
 double yaw_inicial = yaw_actual;
 double ang_objetivo = yaw_inicial + ang_giro_deg * M_PI/180;
 geometry_msgs::Twist msg;
 msg.angular.z = 0.0;
 msg.linear.x = 0.0;
 pb_cmd.publish(msg);
 ros::Rate rate(30);
 while(ros::ok()){
  double error_w = ang_objetivo - yaw_actual;
  error_w = atan2(sin(error_w), cos(error_w));
  if(fabs(error_w) > tolerancia_w)
   msg.angular.z = kp_w * error_w;
  else
   break;
  if(fabs(error_w) < tolerancia_w_ramp)
   msg.angular.z = 0.3 * error_w;
  if (msg.angular.z > vel_ang_max)
   msg.angular.z = vel_ang_max;
  else if(msg.angular.z < -vel_ang_max)
   msg.angular.z = -vel_ang_max;
  msg.linear.x = 0.0;
  pb_cmd.publish(msg);
  ros::spinOnce();
  rate.sleep();
 }
 msg.angular.z = 0.0;
 msg.linear.x = 0.0;
 pb_cmd.publish(msg);
}

void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg){
 dist_frontal = toma_distancia(msg,ang_frontal);
 dist_izq_sup = toma_distancia(msg,ang_izq_sup);
 dist_izq = toma_distancia(msg,ang_izq);
 dist_izq_inf = toma_distancia(msg,ang_izq_inf);
 if(dist_frontal < dist_obstaculo && !obstaculo){
  ROS_INFO_STREAM("Hay un obstaculo a: "<<dist_frontal);
  xo = x;
  yo = y;
  yawo = yaw_actual;
  obstaculo = true;
 }
}

void odomCallback(const nav_msgs::Odometry::ConstPtr& msg){
 double roll, pitch;
 tf::Quaternion q(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w
        );
 tf::Matrix3x3(q).getRPY(roll, pitch, yaw_actual);
 x = msg->pose.pose.position.x;
 y = msg->pose.pose.position.y;
 ROS_INFO_STREAM("y: "<<redondea(y,1)<<"| x: "<<redondea(x,0));
      
}

int main(int argc, char** argv){
 ros::init(argc,argv,"detecta_obstaculo");
 ros::NodeHandle nh;
 ros::Subscriber sb_scan = nh.subscribe("scan",10,scanCallback);
 ros::Subscriber sb_odom = nh.subscribe("/odom", 10, odomCallback);
 pb_cmd = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
 ros::Rate rate(90);
 enum RobotState { AVANZAR, GIRAR, SIGUE_PARED};
 RobotState estado = AVANZAR;

 while(ros::ok()){
  ros::spinOnce();
  switch(estado){
   case AVANZAR:
    ROS_INFO_STREAM("AVANZA");
    if(dist_frontal < dist_obstaculo){
     estado = GIRAR;
    }else{
     avanzar(0);
    }
     break;
   case GIRAR:
    ROS_INFO_STREAM("GIRA");
    girar(-90);
    estado = SIGUE_PARED;
    break;
   case SIGUE_PARED:
    ROS_INFO_STREAM("SIGUE PARED");
    //if(sigue_pared){
     sigue_pared();
     ROS_INFO_STREAM("F: "<< dist_frontal<<"| LS: "<<dist_izq_sup<<"| L: "<<dist_izq<<"| LI: "<<dist_izq_inf<<std::endl);
     if(redondea(y,1)==redondea(yo,1)&&redondea(x,0)!=redondea(xo,0)){
      ROS_INFO_STREAM("TERMINA SIGUE PARED y: "<<redondea(y,1)<<"| yo: "<<redondea(yo,1)<<"| x: "<<redondea(x,0)<<"| xo: "<<redondea(xo,0));
      seguir_pared = false;
      double ang_rot = atan2(sin(yaw_actual-yawo), cos(yaw_actual-yawo));
      ROS_INFO_STREAM("GIRA AHORA: "<<-ang_rot*180/M_PI);
      girar(-ang_rot*180/M_PI);
      estado = AVANZAR;
      obstaculo = false;
     }
    break;    
  }
 rate.sleep();
 }
 return 0;
}
