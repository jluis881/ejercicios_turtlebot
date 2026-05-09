#include <ros/ros.h>
#include <cmath>
#include <sensor_msgs/LaserScan.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>
#include <tf/tf.h>
//#include <ejercicios_turtlebot/AvanzaDist.h>
//#include <ejercicios_turtlebot/GiraAng.h>

ros::Publisher pb_cmd;

double ang_giro_frontal, ang_giro_izq;
double dist_obstaculo = 0.4;
double yaw_actual = 0.0;
double x=0.0, y=0.0;
int alpha_frontal = 15, alpha_izq = 30;
int ang_frontal_der = 360 - alpha_frontal;
int ang_frontal = 0;
int ang_frontal_izq = alpha_frontal;
double bisectriz_frontal = 0.0;
int ang_izq_sup = 90 - alpha_izq;
int ang_izq = 90;
int ang_izq_inf = 90 + alpha_izq;
double bisectriz_izq = 0.0;
double dif_ang = 0.15;
double ang_obj_obstaculo = 1.0;

double dist_frontal_real = 5.0;
double dist_izq_real = 5.0;
double dist_frontal_der = 5.0;
double dist_frontal = 5.0;
double dist_frontal_izq = 5.0;
double dist_izq_sup = 5.0;
double dist_izq = 0.25;
double dist_izq_inf = 5.0;

double vel_lin_max = 0.1;
double vel_lin = 0.075;
double vel_lin_min = 0.06;
double vel_ang_max = 2.0;
double vel_ang = 0.75;
double vel_ang_min = 0.5;

double kp_w = 1.0;
double tolerancia_w = 0.05;
double tolerancia_w_ramp = 0.09;
double kp_lin = 1.0;
double tolerancia_lin = 0.01;

struct Puntos {
    double x;
    double y;
    double yaw;
};
Puntos p[10];


double redondea(double num, int decimales) {
 double factor = std::pow(10.0, decimales);
 return std::round(num*factor)/factor;
}

double rad2dge(double rad){
 return rad*180/M_PI;
}

void parar(){
 geometry_msgs::Twist msg;
 msg.angular.z = 0.0;
 msg.linear.x = 0.0;
 pb_cmd.publish(msg); 
}

void calcula_distancia(){
 dist_frontal_real = (dist_frontal_der * dist_frontal_izq * std::sin(2*alpha_frontal*M_PI/180)) / std::sqrt(pow(dist_frontal_der,2) + pow(dist_frontal_izq,2) - 2*dist_frontal_der*dist_frontal_izq*std::cos(2*alpha_frontal*M_PI/180));
 dist_izq_real = (dist_izq_sup * dist_izq_inf * std::sin(2*alpha_izq*M_PI/180)) / std::sqrt(pow(dist_izq_sup,2) + pow(dist_izq_inf,2) - 2*dist_izq_sup*dist_izq_inf*std::cos(2*alpha_izq*M_PI/180));
 
 bisectriz_frontal = (2 * dist_frontal_der * dist_frontal_izq * std::cos(alpha_frontal*M_PI/180)) / (dist_frontal_der + dist_frontal_izq);
 bisectriz_izq = (2 * dist_izq_sup * dist_izq_inf * std::cos(alpha_izq*M_PI/180)) / (dist_izq_sup + dist_izq_inf);
 
 //ROS_INFO_STREAM("distancia frontal real: "<<dist_frontal_real<<"| distancia izq real: "<<dist_izq_real);
 //ROS_INFO_STREAM("bisectriz frontal: "<<bisectriz_frontal<<"| bisectriz izq: "<<bisectriz_izq);
}

double calcula_ang_giro(){
 return std::asin(dist_frontal_real/bisectriz_frontal) * 180/M_PI;
 //ang_giro_izq = std::asin(dist_izq_real/bisectriz_izq) * 180/M_PI;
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

void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg){
 dist_frontal_der = toma_distancia(msg,ang_frontal_der);
 dist_frontal = toma_distancia(msg,ang_frontal);
 dist_frontal_izq = toma_distancia(msg,ang_frontal_izq);
 dist_izq_sup = toma_distancia(msg,ang_izq_sup);
 dist_izq = toma_distancia(msg,ang_izq);
 dist_izq_inf = toma_distancia(msg,ang_izq_inf);
 //ROS_INFO_STREAM("FD: "<< dist_frontal_der<<"| F: "<<dist_frontal<<"| FI: "<<dist_frontal_izq<<std::endl);
 //ROS_INFO_STREAM("LS: "<<dist_izq_sup<<"| L: "<<dist_izq<<"| LI: "<<dist_izq_inf<<std::endl);
 calcula_distancia();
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
 //ROS_INFO_STREAM("Yaw_actual primero: "<<yaw_actual);
 x = msg->pose.pose.position.x;
 y = msg->pose.pose.position.y;
 //ROS_INFO_STREAM("y: "<<redondea(y,1)<<"| x: "<<redondea(x,0));
      
}


int main (int argc, char** argv){
 ros::init(argc,argv,"nodo_estaciona");
 ros::NodeHandle nh;
 ros::Subscriber sb_scan = nh.subscribe("/scan",10,scanCallback);
 ros::Subscriber sb_odom = nh.subscribe("/odom",10,odomCallback);
 pb_cmd = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
 //ros::ServiceClient client_dist = nh.serviceClient<ejercicios_turtlebot::AvanzaDist>("avanza_dist_server");
 //ros::ServiceClient client_ang = nh.serviceClient<ejercicios_turtlebot::GiraAng>("gira_ang_server");
 //ejercicios_turtlebot::AvanzaDist srv_dist;
 //ejercicios_turtlebot::GiraAng srv_ang;
 
 ros::Rate rate(30);
 enum RobotState { INICIO, AVANZAR, GIRAR, GIRAR_90, GIRO_L1, AVANCE_L1, GIRO_L2, GIRO_L3, AVANCE_L3, GIRO_L4, GIRAR_NEG180, ESTACIONAR, DESESTACIONAR, DESESTACIONAR_AVANCE};
 RobotState estado = INICIO;
 ROS_INFO_STREAM("INICIO");
 bool inicializa = true;
 
 double yaw_inicial1;
 double ang_objetivo1;
 geometry_msgs::Twist msg;
 double error_w1;
 bool avanza = false;
 double avance_lin1;
 double error_lin1;
 double px1, py1, longitud1;
  
 while(ros::ok()){
  ros::spinOnce();
  
  switch(estado){
   case INICIO:
    //ROS_INFO_STREAM("INICIO");
    if(dist_frontal_real < dist_obstaculo){
     parar();
     estado = GIRAR;
     ROS_INFO_STREAM("Se encontro obstaculo");
     
     yaw_inicial1 = yaw_actual;
     ang_objetivo1 = yaw_inicial1 + (-calcula_ang_giro()) * M_PI/180;
     ROS_INFO_STREAM("GIRAR");
    }
    else{
     msg.angular.z = 0.0;
     msg.linear.x = vel_lin_max;
     pb_cmd.publish(msg);
    }
    break;
    
   case AVANZAR:
    //ROS_INFO_STREAM("AVANZA");
    //ROS_INFO_STREAM("Diferencia izquierdas: "<<fabs(dist_izq_sup-dist_izq_inf));
    //ROS_INFO_STREAM("Distancia frontal: "<<dist_frontal<<"| Distancia frontal real: "<<dist_frontal_real);
    /*if(dist_frontal < dist_obstaculo){
     parar();
     estado = GIRAR;
     inicializa = true;
     ROS_INFO_STREAM("Se encontro otro obstaculo");
    }
    else*/ if(dist_izq_real> 2*dist_obstaculo && fabs(dist_izq_sup-dist_izq_inf)<0.2){
     parar();
     p[1].x = x;
     p[1].y = y;
     p[1].yaw = rad2dge(yaw_actual);
     ROS_INFO_STREAM("SE ENCONTRO LUGAR PROPICIO");
     ROS_INFO_STREAM("ingresando para estacionar");
     //girar(90);
     estado = GIRAR_90;
     yaw_inicial1 = yaw_actual;
     ang_objetivo1 = yaw_inicial1 + (90) * M_PI/180;
     ROS_INFO_STREAM("GIRAR 90");
    }
    else{
     
     msg.angular.z = 0.0;
     msg.linear.x = vel_lin_max;
     pb_cmd.publish(msg);
    
     if(fabs(rad2dge(yaw_actual) - p[0].yaw) > alpha_izq){
      ROS_INFO_STREAM("Diferencia mayor o menor a "<< alpha_izq);
      //girar(p[0].yaw - rad2dge(yaw_actual));
      yaw_inicial1 = yaw_actual;
      ang_objetivo1 = yaw_inicial1 + (p[0].yaw - rad2dge(yaw_actual)) * M_PI/180;
      estado = GIRAR;
      ROS_INFO_STREAM("GIRAR");
     }
     
     if(dist_izq < 0.75*dist_obstaculo && fabs(dist_izq_sup-dist_izq_inf)<0.2){
      ROS_INFO_STREAM("Distancia izq menor");
      ROS_INFO_STREAM("gira l1");
      p[3].x = x;
      p[3].y = y;
      p[3].yaw = rad2dge(yaw_actual);
      //girar(p[0].yaw - rad2dge(yaw_actual) - 90);
      parar();
      estado = GIRO_L1;
      yaw_inicial1 = yaw_actual;
      ang_objetivo1 = yaw_inicial1 + (p[0].yaw - rad2dge(yaw_actual) - 90) * M_PI/180;
     }
     if(dist_izq > 1.4*dist_obstaculo && dist_izq < 1.5*dist_obstaculo && fabs((dist_izq_sup-dist_izq_inf)/std::min(dist_izq_sup, dist_izq_inf))<1.1){
      ROS_INFO_STREAM("Distancia izq mayor");
      ROS_INFO_STREAM("gira l3");
      p[3].x = x;
      p[3].y = y;
      p[3].yaw = rad2dge(yaw_actual);
      //girar(rad2dge(yaw_actual) - p[0].yaw + 90);
      parar();
      estado = GIRO_L3;
      yaw_inicial1 = yaw_actual;
      ang_objetivo1 = yaw_inicial1 + (rad2dge(yaw_actual) - p[0].yaw + 90) * M_PI/180;
      
     }
    } 
    break;
    
   case GIRAR:
    //ROS_INFO_STREAM("GIRA");
    //calcula_ang_giro();
    //ROS_INFO_STREAM("Yaw_0: "<<yaw_0<<"| Yaw_actual: "<<radtodge(yaw_actual)<<"| Ang giro: "<<-ang_giro_frontal);
    //girar(-ang_giro_frontal);
    
    error_w1 = ang_objetivo1 - yaw_actual;
    error_w1 = atan2(sin(error_w1), cos(error_w1));
    if(fabs(error_w1) > tolerancia_w)
     msg.angular.z = kp_w * error_w1;
    else{
    
    if(inicializa){
     ROS_INFO_STREAM("Inicializa");
     p[0].x = x;
     p[0].y = y;
     p[0].yaw = rad2dge(yaw_actual);
     inicializa = false;
    }
    
     estado = AVANZAR;
     ROS_INFO_STREAM("AVANZA");
    }
     //break;
    if(fabs(error_w1) < tolerancia_w_ramp)
     msg.angular.z = 0.3 * error_w1;
    if (msg.angular.z > vel_ang_max)
     msg.angular.z = vel_ang_max;
    else if(msg.angular.z < -vel_ang_max)
     msg.angular.z = -vel_ang_max;
    msg.linear.x = 0.0;
    pb_cmd.publish(msg);
    //ros::spinOnce();
    
    
    
    //ROS_INFO_STREAM("Yaw_actual nuevo: "<<radtodge(yaw_actual));
    //estado = AVANZAR;
    break;
   
   case GIRO_L1:
    error_w1 = ang_objetivo1 - yaw_actual;
    error_w1 = atan2(sin(error_w1), cos(error_w1));
    if(fabs(error_w1) > tolerancia_w)
     msg.angular.z = kp_w * error_w1;
    else{
        
     ROS_INFO_STREAM("avanza");
     
     px1 = p[3].x;
     py1 = p[3].y;
     longitud1 = 0.3*dist_obstaculo;
         
     estado = AVANCE_L1;
     parar();
     ROS_INFO_STREAM("Avance l1");
     
     
    }
    if(fabs(error_w1) < tolerancia_w_ramp)
     msg.angular.z = 0.3 * error_w1;
    if (msg.angular.z > vel_ang_max)
     msg.angular.z = vel_ang_max;
    else if(msg.angular.z < -vel_ang_max)
     msg.angular.z = -vel_ang_max;
    msg.linear.x = 0.0;
    pb_cmd.publish(msg);
    //ros::spinOnce();

    break;
   
   case AVANCE_L1:
    
    avance_lin1 = std::sqrt(std::pow(px1 - x, 2) + std::pow(py1 - y, 2));
    error_lin1 = longitud1 - avance_lin1;
    if(error_lin1 >= tolerancia_lin)
     msg.linear.x = kp_lin * error_lin1;
    else{
     parar();
     estado = GIRO_L2;
     yaw_inicial1 = yaw_actual;
     ang_objetivo1 = yaw_inicial1 + (p[0].yaw - rad2dge(yaw_actual)) * M_PI/180;
    }
    if(msg.linear.x < vel_lin_min)
     msg.linear.x = vel_lin_min;
    else if(msg.linear.x > vel_lin_max)
     msg.linear.x = vel_lin_max;
  
    msg.angular.z = 0.0;
    pb_cmd.publish(msg);
    //ros::spinOnce();
    
    break;
   
   
   case GIRO_L2:
    error_w1 = ang_objetivo1 - yaw_actual;
    error_w1 = atan2(sin(error_w1), cos(error_w1));
    if(fabs(error_w1) > tolerancia_w)
     msg.angular.z = kp_w * error_w1;
    else{
        
     estado = AVANZAR;
    }
    if(fabs(error_w1) < tolerancia_w_ramp)
     msg.angular.z = 0.3 * error_w1;
    if (msg.angular.z > vel_ang_max)
     msg.angular.z = vel_ang_max;
    else if(msg.angular.z < -vel_ang_max)
     msg.angular.z = -vel_ang_max;
    msg.linear.x = 0.0;
    pb_cmd.publish(msg);
    //ros::spinOnce();

    break;
   
   
   case GIRO_L3:
    error_w1 = ang_objetivo1 - yaw_actual;
    error_w1 = atan2(sin(error_w1), cos(error_w1));
    if(fabs(error_w1) > tolerancia_w)
     msg.angular.z = kp_w * error_w1;
    else{
     
     ROS_INFO_STREAM("avanza");
     
     px1 = p[3].x;
     py1 = p[3].y;
     longitud1 = 0.4*dist_obstaculo;
         
     estado = AVANCE_L3;
     parar();
     ROS_INFO_STREAM("Avance l3");
     
    }
    if(fabs(error_w1) < tolerancia_w_ramp)
     msg.angular.z = 0.3 * error_w1;
    if (msg.angular.z > vel_ang_max)
     msg.angular.z = vel_ang_max;
    else if(msg.angular.z < -vel_ang_max)
     msg.angular.z = -vel_ang_max;
    msg.linear.x = 0.0;
    pb_cmd.publish(msg);
    //ros::spinOnce();

    break;
   
   case AVANCE_L3:
    
    avance_lin1 = std::sqrt(std::pow(px1 - x, 2) + std::pow(py1 - y, 2));
    error_lin1 = longitud1 - avance_lin1;
    if(error_lin1 >= tolerancia_lin)
     msg.linear.x = kp_lin * error_lin1;
    else{
     parar();
     estado = GIRO_L4;
     yaw_inicial1 = yaw_actual;
     ang_objetivo1 = yaw_inicial1 + (p[0].yaw - rad2dge(yaw_actual)) * M_PI/180;
    }
    if(msg.linear.x < vel_lin_min)
     msg.linear.x = vel_lin_min;
    else if(msg.linear.x > vel_lin_max)
     msg.linear.x = vel_lin_max;
  
    msg.angular.z = 0.0;
    pb_cmd.publish(msg);
    //ros::spinOnce();
    
    break;
   
   
   case GIRO_L4:
    error_w1 = ang_objetivo1 - yaw_actual;
    error_w1 = atan2(sin(error_w1), cos(error_w1));
    if(fabs(error_w1) > tolerancia_w)
     msg.angular.z = kp_w * error_w1;
    else{
        
     estado = AVANZAR;
    }
    if(fabs(error_w1) < tolerancia_w_ramp)
     msg.angular.z = 0.3 * error_w1;
    if (msg.angular.z > vel_ang_max)
     msg.angular.z = vel_ang_max;
    else if(msg.angular.z < -vel_ang_max)
     msg.angular.z = -vel_ang_max;
    msg.linear.x = 0.0;
    pb_cmd.publish(msg);
    //ros::spinOnce();

    break;
   
   
   case GIRAR_90:
      
    error_w1 = ang_objetivo1 - yaw_actual;
    error_w1 = atan2(sin(error_w1), cos(error_w1));
    if(fabs(error_w1) > tolerancia_w)
     msg.angular.z = kp_w * error_w1;
    else{
     if (avanza==true){    
      estado = AVANZAR;
      avanza = false;
     }
     else{
      estado = ESTACIONAR;
      ROS_INFO_STREAM("ESTACIONAR");
     }
    }
     //break;
    if(fabs(error_w1) < tolerancia_w_ramp)
     msg.angular.z = 0.3 * error_w1;
    if (msg.angular.z > vel_ang_max)
     msg.angular.z = vel_ang_max;
    else if(msg.angular.z < -vel_ang_max)
     msg.angular.z = -vel_ang_max;
    msg.linear.x = 0.0;
    pb_cmd.publish(msg);
    //ros::spinOnce();
    break;
   
   case GIRAR_NEG180:
      
    error_w1 = ang_objetivo1 - yaw_actual;
    error_w1 = atan2(sin(error_w1), cos(error_w1));
    if(fabs(error_w1) > tolerancia_w)
     msg.angular.z = kp_w * error_w1;
    else{
         
     p[2].x = x;
     p[2].y = y;
     p[2].yaw = rad2dge(yaw_actual);
     ROS_INFO_STREAM("Estacionado");
     estado = DESESTACIONAR;
     ROS_INFO_STREAM("DESESTACIONAR");
    }
     //break;
    if(fabs(error_w1) < tolerancia_w_ramp)
     msg.angular.z = 0.3 * error_w1;
    if (msg.angular.z > vel_ang_max)
     msg.angular.z = vel_ang_max;
    else if(msg.angular.z < -vel_ang_max)
     msg.angular.z = -vel_ang_max;
    msg.linear.x = 0.0;
    pb_cmd.publish(msg);
    //ros::spinOnce();
    break;
    
   case ESTACIONAR:
    if(dist_frontal < dist_obstaculo){
     ROS_INFO_STREAM("Se encontro pared, estacionando...");
     parar();
     //girar(-180);
     
     yaw_inicial1 = yaw_actual;
     ang_objetivo1 = yaw_inicial1 + (-180) * M_PI/180;
     
     estado = GIRAR_NEG180;
    }
    else{
     
     msg.angular.z = 0.0;
     msg.linear.x = vel_lin_max;
     pb_cmd.publish(msg);
    }
    break;
    
   case DESESTACIONAR:
    //ROS_INFO_STREAM("Giro para desestacionar");
    //girar((90-atan2(p[2].y-p[1].y , p[2].x-p[1].x)) + (90 - p[2].yaw));
    ROS_INFO_STREAM("ahora volver");
    px1 = p[2].x;
    py1 = p[2].y;
    //longitud1 = std::pow(p[2].x-p[1].x, 2); //OJO
    longitud1 = std::sqrt(std::pow(p[2].x-p[1].x, 2) + std::pow(p[2].y-p[1].y, 2));
    estado = DESESTACIONAR_AVANCE;

    break;
    
   case DESESTACIONAR_AVANCE:
    
    avance_lin1 = std::sqrt(std::pow(px1 - x, 2) + std::pow(py1 - y, 2));
    error_lin1 = longitud1 - avance_lin1;
    if(error_lin1 >= tolerancia_lin)
     msg.linear.x = kp_lin * error_lin1;
    else{
     ROS_INFO_STREAM("volvi donde empece el estacionamiento");
     estado = GIRAR_90;
     yaw_inicial1 = yaw_actual;
     ang_objetivo1 = yaw_inicial1 + (90) * M_PI/180;
     ROS_INFO_STREAM("GIRAR 90");
     avanza = true;
    }
    if(msg.linear.x < vel_lin_min)
     msg.linear.x = vel_lin_min;
    else if(msg.linear.x > vel_lin_max)
     msg.linear.x = vel_lin_max;
  
    msg.angular.z = 0.0;
    pb_cmd.publish(msg);
    //ros::spinOnce();
    
    break;
  }
 rate.sleep();
 }
 
 return 0;
}
