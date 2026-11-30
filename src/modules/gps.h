#ifndef GPS_H
#define GPS_H

#include <TinyGPSPlus.h>
#include "../structs/sensordata.h"
#include "../structs/config.h"

String getGPSTimeMinsSecs();
String getGPSTimeMins();
String getGPSDate();
void getGPSData();
unsigned long distance2waypoint(double waypoint_latt, double waypoint_long);
float coarse2waypoint(double waypoint_latt, double waypoint_long);
float CalcRelHeading(float compforheading,float coarseforWaypoint);
// void checkGPSFix();

#endif