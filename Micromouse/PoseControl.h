#pragma once


#include <math.h>
#include "Calibration.h"

namespace PoseControl {
static constexpr float kPi = 3.14159265358979323846f;
inline float clampf(float v,float lo,float hi){return v<lo?lo:(v>hi?hi:v);}
inline float rad(float deg){return deg*(kPi/180.0f);}
inline float deg(float rad){return rad*(180.0f/kPi);}

struct Geometry {
  float wheelDiameterCm=Calibration::wheelDiameterCm;
  float wheelBaseCm=Calibration::wheelBaseCm;
  float slots=(float)Calibration::encoderSlots;
  float kDist=Calibration::distanceScale;
  float kTheta=Calibration::headingScale;
  float linearPulsesPerCm() const {return slots/(kPi*wheelDiameterCm)*kDist;}
  float angularPulsesPerCm() const {return slots/(kPi*wheelDiameterCm)*kTheta;}
  float effectiveBaseCm() const {return wheelBaseCm*kTheta/kDist;}
  float turnPulsesPerWheel(float angleDeg) const {
    return fabsf(rad(angleDeg))*wheelBaseCm*0.5f*angularPulsesPerCm();
  }
  float anglePerOneOpposedPulseDeg() const {
    return deg(2.0f/(angularPulsesPerCm()*wheelBaseCm));
  }
};

struct Pose {
  float pathCm=0.0f;
  float angleRad=0.0f;
  void integrate(float signedPulsesL,float signedPulsesR,const Geometry &g){
    const float dl=signedPulsesL/g.linearPulsesPerCm();
    const float dr=signedPulsesR/g.linearPulsesPerCm();
    pathCm+=0.5f*(dl+dr);
    angleRad+=(dr-dl)/g.effectiveBaseCm();
  }
};

struct Gains {
  float ks=Calibration::positionKp;
  float ktheta=Calibration::headingKp;
  float kv=0.0f;
  float kw=0.0f;
  float maxCenterPps=Calibration::maxMovePps;
  float maxTurnPps=Calibration::maxTurnPps;
  float maxLinearAccPps2=350.0f;
  float maxTurnAccPps2=250.0f;
  float moveAngleCorrFrac=0.30f;
  float turnCenterCorrFrac=0.35f;
};

struct Reference {
  float leftPps=0.0f;
  float rightPps=0.0f;
  float linearErrorCm=0.0f;
  float angleErrorDeg=0.0f;
};

inline Reference compute(const Geometry&g,const Gains&c,const Pose&p,
                         float goalPathCm,float goalAngleRad,
                         float estimatedLinearCmS,float estimatedOmegaRadS,
                         float dt,bool turning,int travelSign,float &lastLeft,float &lastRight) {
  Reference o;
  o.linearErrorCm=goalPathCm-p.pathCm;
  o.angleErrorDeg=deg(goalAngleRad-p.angleRad);
  const float q=g.linearPulsesPerCm(), b=g.effectiveBaseCm();
  float v=c.ks*o.linearErrorCm-c.kv*estimatedLinearCmS;
  float w=c.ktheta*(goalAngleRad-p.angleRad)-c.kw*estimatedOmegaRadS;
  const float vMax=(turning?c.maxTurnPps:c.maxCenterPps)/q;
  const float wMax=2.0f*c.maxTurnPps/(q*b);
  v=clampf(v,-vMax,vMax);
  w=clampf(w,-wMax,wMax);
  if(turning) {

    const float lim=c.turnCenterCorrFrac*0.5f*b*fabsf(w);
    v=clampf(v,-lim,lim);
  } else {

    const float lim=c.moveAngleCorrFrac*2.0f*fabsf(v)/b;
    w=clampf(w,-lim,lim);
  }
  float l=q*(v-0.5f*b*w),r=q*(v+0.5f*b*w);
  const float maxPps=turning?c.maxTurnPps:c.maxCenterPps;
  float peak=fmaxf(fabsf(l),fabsf(r));
  if(peak>maxPps) {const float factor=maxPps/peak;l*=factor;r*=factor;}

  const int expectedL=turning?(travelSign<0?+1:-1):travelSign;
  const int expectedR=turning?-expectedL:travelSign;
  if(l*expectedL<0) l=0;
  if(r*expectedR<0) r=0;

  const float maxDelta=(turning?c.maxTurnAccPps2:c.maxLinearAccPps2)*dt;
  l=clampf(l,lastLeft-maxDelta,lastLeft+maxDelta);
  r=clampf(r,lastRight-maxDelta,lastRight+maxDelta);
  lastLeft=l;lastRight=r;
  o.leftPps=l;o.rightPps=r;
  return o;
}
}
