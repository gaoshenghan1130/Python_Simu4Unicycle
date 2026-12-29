#include <math.h>
int model(const double*x,double F,double M2,double*dx);
// cfg: R,omega,mr,g,kappa,C0,re,Kl0,Kl1,Kl2
static double force(const double*x,const double*g,const double*c){
 double sigerr=x[2]-c[5];
 return c[2]*(c[3]*x[6]+c[0]*c[1]*x[2])-g[0]*x[0]-g[1]*x[3]-g[2]*(x[8]-c[6])-(g[3]+c[4]*g[4])*x[6]-g[4]*sigerr;
}
static int rhs(const double*x,const double*g,const double*c,double*dx){
 double yawtilt=x[2]*tan(x[6]);
 double torque=-c[7]*(x[1]-yawtilt-c[1])-c[8]*(x[4]-yawtilt)-c[9]*x[9];
 return model(x,force(x,g,c),torque,dx);
}
// Shared objective: normalized state/force integral, terminal-window error, peak force cost.
double evaluate(const double*g,const double*c,const double*xinit,double dt,double horizon,double*out){
 double x[12],k1[12],k2[12],k3[12],k4[12],tmp[12];
 for(int j=0;j<12;j++)x[j]=xinit[j];
 double J=0,tail=0,maxF=0,maxlean=0,maxr=0;
 int n=(int)round(horizon/dt);
 for(int i=0;i<=n;i++){
  for(int j=0;j<12;j++)if(!isfinite(x[j])||fabs(x[j])>1e6)return 1e8+(n-i)*1e3;
  if(fabs(x[6])>1.4835298642||fabs(x[9])>1.4835298642)return 1e8+(n-i)*1e3;
  double F=force(x,g,c),th=x[6]/0.1745329252,rr=(x[8]-c[6])/.1,rd=(c[0]*x[0]+x[3])/.1;
  if(fabs(F)>maxF)maxF=fabs(F);if(fabs(x[6])>maxlean)maxlean=fabs(x[6]);if(fabs(x[8])>maxr)maxr=fabs(x[8]);
  double weight=(i==0||i==n)?.5:1.;
  J+=weight*dt*(th*th+rr*rr+.05*pow(x[0]/.5,2)+.05*rd*rd+.1*pow(F/60.,2));
  if(i*dt>=horizon-5.)tail+=weight*dt*(pow(x[6]/.01745329252,2)+pow((x[8]-c[6])/.01,2)+pow((x[2]-c[5])/.1,2))/5.;
  if(i==n)break;
  if(!rhs(x,g,c,k1))return 1e9;
  for(int j=0;j<12;j++)tmp[j]=x[j]+dt*k1[j]/2.;
  if(!rhs(tmp,g,c,k2))return 1e9;
  for(int j=0;j<12;j++)tmp[j]=x[j]+dt*k2[j]/2.;
  if(!rhs(tmp,g,c,k3))return 1e9;
  for(int j=0;j<12;j++)tmp[j]=x[j]+dt*k3[j];
  if(!rhs(tmp,g,c,k4))return 1e9;
  for(int j=0;j<12;j++)x[j]+=dt*(k1[j]+2*k2[j]+2*k3[j]+k4[j])/6.;
 }
 out[0]=maxlean;out[1]=maxr;out[2]=maxF;out[3]=x[6];out[4]=J;out[5]=tail;
 return J+2*tail+.1*pow(maxF/60.,2);
}
