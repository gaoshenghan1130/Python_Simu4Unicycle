function report = check_yaw_sign_conventions
%CHECK_YAW_SIGN_CONVENTIONS Diagnostic only; does not modify simulation/CSV.
% Evaluates row 3 of M*dsigma+c=0 on measured states in launch+[0,.52] s.
% This row has no direct F or M2 term, so the check does not assume a
% current-to-torque conversion. Rate derivatives use a 3-packet moving mean;
% noisy telemetry and imperfect plant parameters still affect the residual.
% Reversed-angle candidates always reverse their angular rates as well.
% Several candidates are observationally similar: lower RMS is evidence of
% a relative coordinate mismatch, not proof that yaw alone needs reversing.
root=fileparts(mfilename('fullpath'));
ref=jsondecode(fileread(fullfile(root,'data','balancing_matlab_reference.json')));p=ref.model;
addpath(fileparts(fileparts(root)),fullfile(fileparts(fileparts(root)),'model'));
files={'fixedwithoutreset.csv','currentFFwithoutreset.csv','currentFFwithreset.csv'};
% Sign order: theta,r,psi,phi,gamma. Angles and their rates are always paired.
signs=[1 1 1 1 1;1 1 -1 1 1;1 1 1 -1 1;-1 -1 1 1 1;1 1 1 -1 -1];
labels={'native','yaw reversed','wheel reversed','theta+rod reversed','wheel+gamma reversed'};
rows=struct([]); rowIndex=0;
for trial=1:3
 [raw,launch]=readLog(fullfile(root,'data',files{trial}),1);t=raw(:,1)-launch;
 keep=t>=0 & t<=.52;raw=raw(keep,:);t=t(keep);
 fprintf('TRIAL %s\n',files{trial});
 for j=1:size(signs,1)
  a=raw;
  a(:,[2 3])=a(:,[2 3])*signs(j,1);a(:,[10 11])=a(:,[10 11])*signs(j,2);
  a(:,[8 9])=a(:,[8 9])*signs(j,3);a(:,[6 7])=a(:,[6 7])*signs(j,4);a(:,[4 5])=a(:,[4 5])*signs(j,5);
  th=a(:,2);om=a(:,9);X=[a(:,3),a(:,7)+om.*sin(th),om.*cos(th),a(:,11)-p.R*a(:,3),a(:,5)+om.*sin(th),a(:,8),th,a(:,6),a(:,10),a(:,4),zeros(size(a,1),2)];
  sm=movmean(X(:,1:5),3,1);dS=zeros(size(sm));for k=1:5,dS(:,k)=gradient(sm(:,k),t);end
  residual=zeros(size(t));predicted=zeros(size(t));
  for k=1:numel(t)
   M=mass_matrix(X(k,:)',p);c=model_residual(X(k,:)',[0;0],p);
   residual(k)=M(3,:)*dS(k,:)'+c(3);
   predicted(k)=(-c(3)-M(3,[1 2 4 5])*dS(k,[1 2 4 5])')/M(3,3);
  end
  ii=3:numel(t)-2;
  fprintf('%s: unactuated yaw-equation RMS=%.6f, observed sigma3dot mean=%.6f predicted mean=%.6f\n',labels{j},sqrt(mean(residual(ii).^2)),mean(dS(ii,3)),mean(predicted(ii)));
  rowIndex=rowIndex+1;
  rows(rowIndex).trial=string(files{trial});
  rows(rowIndex).coordinate_test=string(labels{j});
  rows(rowIndex).yaw_equation_rms_Nm=sqrt(mean(residual(ii).^2));
  rows(rowIndex).observed_sigma3_dot_radps2=mean(dS(ii,3));
  rows(rowIndex).predicted_sigma3_dot_radps2=mean(predicted(ii));
 end
end
report=struct2table(rows);
end
function [data,launch]=readLog(path,index)
text=strrep(fileread(path),'\r\n','');
rows=regexp(text,'\r\n|\n|\r','split');
data=zeros(numel(rows),11); count=0; pending=false; launches=[];
for i=1:numel(rows)
    line=strtrim(rows{i});
    if isempty(line)||startsWith(line,'Timestamp'),continue;end
    cmd=regexp(line,'^---\s*CHIP CMD:\s*(.*?)\s*---$','tokens','once');
    if ~isempty(cmd)
        pending=pending||strcmp(strtrim(cmd{1}),'LAUNCH BEGIN');continue;
    end
    fields=strsplit(line,',');
    assert(numel(fields)>=11,'Invalid CSV row: %s:%d',path,i);
    values=str2double(fields(1:11));
    assert(all(isfinite(values)),'Nonfinite CSV row: %s:%d',path,i);
    if count>0,assert(values(1)>data(count,1),'Clock reset/duplicate in %s',path);end
    count=count+1;data(count,:)=values;
    if pending,launches(end+1)=values(1);pending=false;end %#ok<AGROW>
end
assert(~pending && count>=2 && index>=1 && index==fix(index) && index<=numel(launches), ...
    'Missing launch packet or insufficient data: %s',path);
data=data(1:count,:);launch=launches(index);
end
