#include <math.h>
#include <stddef.h>
int model(const double*x,double F,double M2,double*dx){
double M[25]={0},c[5]={0},dq[7]={0}; double F1=-F;
const double g=9.8100000000000005;
const double R=0.253;
const double mw=2.4359999999999999;
const double JW1=0.090999218389999997;
const double JW2=0.045914277679999997;
const double mr=2.2999999999999998;
const double JR=0.051762900000000001;
const double BR=0;
const double h=0.025000000000000001;
const double mp=2.7989999999999999;
const double JPx=0.012904182130000001;
const double JPy=0.020902198949999999;
const double JPz=0.011187116069999999;
const double BP=0;
const double s1=x[0];
const double s2=x[1];
const double s3=x[2];
const double sr=x[3];
const double sg=x[4];
const double psi=x[5];
const double theta=x[6];
const double phi=x[7];
const double r=x[8];
const double gamma=x[9];
const double xG=x[10];
const double yG=x[11];
M[0]=JPz + JR + JW2 + pow(R, 2)*mp + pow(R, 2)*mw + 2*R*h*mp*cos(gamma) + mr*pow(r, 2) + (JPx - JPz + pow(h, 2)*mp)*pow(cos(gamma), 2);
M[2]=-R*h*mp*sin(gamma) + (-JPx + JPz - pow(h, 2)*mp)*sin(gamma)*cos(gamma);
M[10]=M[2];
M[6]=JW1 + pow(R, 2)*mp + pow(R, 2)*mr + pow(R, 2)*mw;
M[7]=-R*mr*r;
M[11]=M[7];
M[9]=R*h*mp*cos(gamma);
M[21]=M[9];
M[12]=JPz + JR + JW2 + mr*pow(r, 2) + (JPx - JPz + pow(h, 2)*mp)*pow(sin(gamma), 2);
M[18]=mr;
M[24]=JPy + pow(h, 2)*mp;
c[0]=BR*pow(R, 2)*s1 + BR*R*sr + F1*R - R*g*(mp + mw)*sin(theta) + R*mr*r*pow(s1, 2) - g*h*mp*sin(theta)*cos(gamma) + g*mr*r*cos(theta) + 2*mr*r*s1*sr + s1*s3*(R*h*mp*sin(gamma)*tan(theta) + (JPx - JPz + pow(h, 2)*mp)*sin(gamma)*cos(gamma)*tan(theta)) + s1*sg*(-2*R*h*mp*sin(gamma) - (2*JPx - 2*JPz + 2*pow(h, 2)*mp)*sin(gamma)*cos(gamma)) + s2*s3*(-JW1 - pow(R, 2)*mp - pow(R, 2)*mw - R*h*mp*cos(gamma) - R*mr*r*tan(theta)) + pow(s3, 2)*(R*h*mp*cos(gamma)*tan(theta) + mr*pow(r, 2)*tan(theta) + (JPx - JPz + pow(h, 2)*mp)*pow(cos(gamma), 2)*tan(theta) + (JPz + JR + JW2)*tan(theta)) + s3*sg*(JPx - JPy - JPz - 2*R*h*mp*cos(gamma) - (2*JPx - 2*JPz + 2*pow(h, 2)*mp)*pow(cos(gamma), 2));
c[1]=BP*s2 - BP*sg - M2 - R*h*mp*pow(s3, 2)*sin(gamma) - R*h*mp*pow(sg, 2)*sin(gamma) - 2*R*mr*s3*sr + s1*s3*(pow(R, 2)*(mp - mr + mw) + R*h*mp*cos(gamma) + R*mr*r*tan(theta));
c[2]=JW1*s1*s2 + R*h*mp*s2*s3*sin(gamma) + g*h*mp*sin(gamma)*sin(theta) + 2*mr*r*s3*sr + s1*s3*(R*mr*r - mr*pow(r, 2)*tan(theta) + (-JPx + JPz - pow(h, 2)*mp)*pow(sin(gamma), 2)*tan(theta) + (-JPz - JR - JW2)*tan(theta)) + s1*sg*(-JPx + JPy + JPz + (2*JPx - 2*JPz + 2*pow(h, 2)*mp)*pow(sin(gamma), 2)) + pow(s3, 2)*(-JPx + JPz - pow(h, 2)*mp)*sin(gamma)*cos(gamma)*tan(theta) + 2*s3*sg*(JPx - JPz + pow(h, 2)*mp)*sin(gamma)*cos(gamma);
c[3]=BR*R*s1 + BR*sr + F1 + R*mr*s2*s3 + g*mr*sin(theta) - mr*r*pow(s1, 2) - mr*r*pow(s3, 2);
c[4]=-BP*s2 + BP*sg + M2 + R*h*mp*s2*s3*sin(gamma)*tan(theta) - g*h*mp*sin(gamma)*cos(theta) + pow(s1, 2)*(R*h*mp*sin(gamma) + (JPx - JPz + pow(h, 2)*mp)*sin(gamma)*cos(gamma)) + s1*s3*(JPx - JPz + R*h*mp*cos(gamma) + pow(h, 2)*mp - (2*JPx - 2*JPz + 2*pow(h, 2)*mp)*pow(sin(gamma), 2)) + pow(s3, 2)*(-JPx + JPz - pow(h, 2)*mp)*sin(gamma)*cos(gamma);
dq[0]=s3/cos(theta);
dq[1]=s1;
dq[2]=s2 - s3*tan(theta);
dq[3]=R*s1 + sr;
dq[4]=-s3*tan(theta) + sg;
dq[5]=R*s1*sin(psi)*cos(theta) + R*s2*cos(psi);
dq[6]=-R*s1*cos(psi)*cos(theta) + R*s2*sin(psi);

for(int i=0;i<5;i++)c[i]=-c[i];
for(int k=0;k<5;k++){
 int pivot=k;for(int i=k+1;i<5;i++)if(fabs(M[i*5+k])>fabs(M[pivot*5+k]))pivot=i;
 if(fabs(M[pivot*5+k])<1e-14)return 0;
 if(pivot!=k){for(int j=k;j<5;j++){double v=M[k*5+j];M[k*5+j]=M[pivot*5+j];M[pivot*5+j]=v;}double v=c[k];c[k]=c[pivot];c[pivot]=v;}
 for(int i=k+1;i<5;i++){double v=M[i*5+k]/M[k*5+k];for(int j=k+1;j<5;j++)M[i*5+j]-=v*M[k*5+j];c[i]-=v*c[k];}
}
for(int i=4;i>=0;i--){double v=c[i];for(int j=i+1;j<5;j++)v-=M[i*5+j]*dx[j];dx[i]=v/M[i*5+i];}
for(int i=0;i<7;i++)dx[5+i]=dq[i];return 1;
}
