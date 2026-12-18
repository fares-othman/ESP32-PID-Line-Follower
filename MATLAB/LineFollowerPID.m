function LineFollowerPID(logfile)
% Run LineFollowerPID for simulation or LineFollowerPID('lap.csv') for a log.
% No change to the ESP32 firmware. No extra MATLAB toolboxes required.
out=fullfile(fileparts(mfilename('fullpath')),'PID_results');
if ~exist(out,'dir'), mkdir(out); end
if nargin>0, measured(logfile,out); return; end
dt=0.01;
theta=linspace(-pi/2,0,25)';
path=[linspace(0,.6,13)' zeros(13,1); .6+.25*cos(theta(2:end)) .25+.25*sin(theta(2:end)); ...
      .85*ones(20,1) .25+(1:20)'*.05];
% Original 7 s calculation for reproducibility only. No ranking of partial runs.
gains=[50 10 2;60 10 2;60 10 10;60 10 20;60 10 25;60 10 35];
legacy=zeros(6,3);
for j=1:6
    r=drive(gains(j,:),dt,path,true);
    legacy(j,:)=[r.iae r.peak r.stop];
end
disp('Original 7 s model. Zero stop time does not indicate completion.');
old=array2table([gains legacy],'VariableNames',{'Kp','Ki','Kd','IAE_mm_s','Peak_mm','Stop_s'});
disp(old); writetable(old,fullfile(out,'Legacy.csv'));
% Full-track sweep, signed wheel commands and virtual ADC sensors.
G=zeros(45,10); n=0;
for kp=[40 50 60]
 for ki=[5 10 15]
  for kd=[2 10 20 25 35]
    n=n+1; g=[kp ki kd]; r=drive(g,dt,path,false);
    G(n,:)=[g r.finish r.missing r.iae r.peak r.rms r.time max(abs(r.z(:,6)))];
  end
 end
end
T=array2table(G,'VariableNames',{'Kp','Ki','Kd','Finished','MissingSamples','IAE_mm_s','Peak_mm','RMS_mm','Time_s','PeakPWMCorrection'});
writetable(T,fullfile(out,'FullTrack.csv'));
valid=find(G(:,4)==1 & G(:,5)==0);
assert(~isempty(valid),'No complete run with uninterrupted line detection.');
[~,idx]=sortrows(G(valid,[6 7 10]),[1 2 3]); best=valid(idx(1));
chosen=[50 10 2;60 10 25;60 10 35;G(best,1:3)];
fprintf('Simulation only. Best IAE within grid: Kp=%g Ki=%g Kd=%g\n',G(best,1:3));
disp(T(ismember(G(:,1:3),chosen,'rows'),:))
% Independent reference values in the companion PDF; never used for ranking.
ref=[11.6142 3.1373;8.0675 1.7611;8.2385 2.1348;6.5258 2.1398];
for j=1:4
    q=drive(chosen(j,:),dt,path,false);
    if any(abs([q.iae q.peak]-ref(j,:))>.02), warning('Reference mismatch in comparison row %d',j); end
end
if any(G(best,1:3)~=[60 5 20]), warning('Ranking differs from reference.'); end
fig=figure('Color','w','Name','Full track | simulation','Position',[50 50 1100 740]);
subplot(2,2,1);plot(path(:,1),path(:,2),'k:','LineWidth',3);hold on;axis equal;grid on
xlabel('x (m)');ylabel('y (m)');title('Axle midpoint and reference path');
colors=[.82 .28 .12;.14 .36 .72;.02 .52 .40]; labels=cell(1,3);
for j=1:3
    g=chosen([1 2 4],:);g=g(j,:);labels{j}=sprintf('%g / %g / %g',g);
    r=drive(g,dt,path,false);z=r.z;
    H=array2table(z,'VariableNames',{'t','x_m','y_m','absDist_mm','e','u','vL','vR','pwmL','pwmR','rL','rC','rR','P','I','D','lost'});
    writetable(H,fullfile(out,sprintf('P%g_I%g_D%g.csv',g)));
    subplot(2,2,1);plot(z(:,2),z(:,3),'Color',colors(j,:));
    subplot(2,2,2);hold on;plot(z(:,1),z(:,4),'Color',colors(j,:),'LineWidth',1.3);
    subplot(2,2,3);hold on;plot(z(:,1),z(:,6),'Color',colors(j,:));
    subplot(2,2,4);hold on;plot(z(:,1),z(:,7),'-','Color',colors(j,:));plot(z(:,1),z(:,8),'--','Color',colors(j,:));
end
subplot(2,2,2);grid on;xlabel('Time (s)');ylabel('Distance (mm)');title('Absolute axle error');legend(labels);
subplot(2,2,3);grid on;xlabel('Time (s)');ylabel('PWM');title('Steering correction');legend(labels);
subplot(2,2,4);grid on;xlabel('Time (s)');ylabel('Speed (m/s)');title('Left solid / right dashed');
print(fig,fullfile(out,'FullTrack.png'),'-dpng','-r180');
end

function r=drive(g,dt,path,legacy)
N=round(20/dt);if legacy,N=700;end
x=0;y=0;h=0;vl=0;vr=0;acc=0;prev=0;df=0;u=0;miss=0;
r.stop=0;r.finish=false;Z=zeros(N,17);n=0;
lag=1-exp(-dt/.10); offsets=[.02 0 -.02];
for k=1:N
    co=cos(h);si=sin(h);P=0;I=0;D=0;adc=[0 0 0];
    if legacy
        d=polyDist(path,x,y);
        if abs(d)>.06,r.stop=k*dt;break;end
        e=max(-1,min(1,d/.020));
    else
        d=trackDist(x,y);
        ds=trackDist(x+.045*co-offsets*si,y+.045*si+offsets*co);
        % Assumed white=0 and black=3600 ADC counts. Triangular optical response.
        adc=round(3600*max(0,1-ds/.020));
        if sum(adc)<720,miss=miss+1;else,miss=0;end
        if (miss-1)*10>600,r.stop=k*dt;break;end
        if sum(adc)<3.6,e=prev;else,e=(adc(3)-adc(1))/sum(adc);end
    end
    if miss>0
        P=g(1)*prev; % Hold u, prev, acc and df until tracking resumes.
    else
        P=g(1)*e;acc=acc+e*dt;
        if g(2)>0,acc=min(35/g(2),max(-35/g(2),acc));end
        I=g(2)*acc;
        df=df+dt/(.040+dt)*((e-prev)/dt-df);D=g(3)*df;
        u=P+I+D;
        if ~legacy && abs(u)>110,acc=acc-e*dt;end
        u=max(-110,min(110,u));prev=e;
    end
    pwm=85+[u -u];
    if legacy,pwm=max(0,min(255,pwm));else,pwm=max(-255,min(255,round(pwm)));end
    v=sign(pwm).*max(0,abs(pwm)-15)*.0026;
    vl=vl+lag*(v(1)-vl);vr=vr+lag*(v(2)-vr);
    n=n+1;Z(n,:)=[k*dt x y abs(d)*1000 e u vl vr pwm adc P I D miss>0];
    x=x+.5*dt*(vl+vr)*co;y=y+.5*dt*(vl+vr)*si;
    h=h+dt*(vr-vl)/.125;
    if ~legacy && y>=1.25,r.finish=abs(x-.85)<=.020;break;end
end
r.z=Z(1:n,:);r.time=k*dt;r.missing=sum(r.z(:,17));
a=r.z(:,4);r.iae=dt*sum(a);r.peak=max(a);r.rms=sqrt(mean(a.^2));
end

function d=trackDist(x,y)
% Exact quarter circle with tangent extensions for the sensor bar at finish.
d=min(hypot(max(0,x-.6),y),hypot(x-.85,min(0,y-.25)));
onArc=x>=.6 & y<=.25;
d(onArc)=min(d(onArc),abs(.25-hypot(x(onArc)-.6,y(onArc)-.25)));
end

function d=polyDist(p,x,y)
a=p(1:end-1,:);v=diff(p);rx=x-a(:,1);ry=y-a(:,2);
s=max(0,min(1,(rx.*v(:,1)+ry.*v(:,2))./sum(v.^2,2)));
qx=a(:,1)+s.*v(:,1);qy=a(:,2)+s.*v(:,2);
[d,j]=min(hypot(x-qx,y-qy));
if v(j,1)*(y-qy(j))-v(j,2)*(x-qx(j))<0,d=-d;end
end

function measured(file,out)
T=readtable(file);fields={'t','e','P','I','D','u','pwmL','pwmR','rL','rC','rR'};
assert(all(ismember(fields,T.Properties.VariableNames)),'Use the original CSV header.');
X=T{:,fields};
assert(isnumeric(X) && height(T)>2 && all(isfinite(X(:))) && all(diff(T.t)>0) && all(abs(T.e)<=1),'Invalid log');
M=table(T.t(end)-T.t(1),1000*median(diff(T.t)),sqrt(mean(T.e.^2)),trapz(T.t,abs(T.e)),max(abs(T.e)),100*mean(abs(T.u)>=109.95),...
'VariableNames',{'Duration_s','Median_ms','Normalized_RMS','Normalized_IAE_s','Normalized_peak','Saturation_pct'});
disp(M);[~,name]=fileparts(file);writetable(M,fullfile(out,['Measured_' name '.csv']));
figure('Color','w');subplot(3,1,1);plot(T.t,T.e);ylabel('Normalized e');grid on
subplot(3,1,2);plot(T.t,[T.P T.I T.D T.u]);legend('P','I','D','u');grid on
subplot(3,1,3);plot(T.t,[T.pwmL T.pwmR]);legend('Left','Right');ylabel('PWM');xlabel('Time (s)');grid on
end
