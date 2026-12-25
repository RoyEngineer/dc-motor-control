function study
rng(241,'twister'); h=.01; t=(0:599)'*h;
C=pidtune(tf(2,[1 12 20.02]),'PIDF',10);
base=[C.Kp C.Ki C.Kd]; F=C.Tf;
lo=[5 10 0]; hi=[160 500 10]; n=32;
p=lo+rand(n,3).*(hi-lo); p(1,:)=base; v=zeros(n,3);
best=p; loss=inf(n,1); hist=zeros(40,1);
train=plant(ones(n,1),ones(n,1),h);
for k=1:40
    [y,u,r]=runloop(train,2,t,h,p,F,[],zeros(numel(t),n));
    z=h*sum(abs(r-y))'+.0003*sum(abs(diff([zeros(1,n);u])))';
    if k==1, disp(z(1)); end
    ok=z<loss; best(ok,:)=p(ok,:); loss(ok)=z(ok);
    [hist(k),j]=min(loss); opt=best(j,:);
    v=.68*v+1.5*rand(n,3).*(best-p)+1.5*rand(n,3).*(opt-p);
    p=min(hi,max(lo,p+v));
end
disp([base;opt]);disp([F hist(end)])
writematrix(hist,'convergence.csv'); writematrix([[base;opt] [F;F]],'gains.csv');
M=design(h); rng(812,'twister');
names=["PID","PSO_PID","MPC"]; data=[];
for s=1:10
    R=1; J=1;
    if s==5, R=1.3; end
    if s==6, J=1.5; end
    if s==9, R=.7+.6*rand(100,1); J=.5+rand(100,1); end
    if s==10, R=1.3; J=1.5; end
    N=numel(R); P=plant(R,J,h); noise=zeros(numel(t),N);
    if ismember(s,[4 10]), noise=.005*randn(size(noise)); end
    trace=t;
    for c=1:3
        g=base; m=[];
        if c==2, g=opt; elseif c==3, m=M; end
        tic; [y,u,r,a,L]=runloop(P,s,t,h,repmat(g,N,1),F,m,noise); elapsed=toc;
        assert(all(isfinite(y),'all') && max(abs(u),[],'all')<=24)
        e=abs(r-y); tv=sum(abs(diff([zeros(1,N);u])));
        rise=nan(1,N); settle=rise;
        if s~=3
            for q=1:N
                i=find(y(:,q)>=.1,1); j=find(y(:,q)>=.9,1);
                if ~isempty(j),rise(q)=(j-i)*h;end
                j=find(e(:,q)>.02,1,'last');
                if j<numel(t),settle(q)=t(j+1);end
            end
        end
        data=[data;[s+zeros(1,N); c+zeros(1,N);1:N;R';J';h*sum(e);h*sum(e.^2);...
           h*sum(t.*e);tv;sqrt(mean(u.^2));mean(e(end-49:end,:));...
           rise;settle;100*(max(y)-1);elapsed+zeros(1,N)]']; %#ok<AGROW>
        trace=[trace y(:,1) u(:,1) a(:,1)]; %#ok<AGROW>
    end
    writetable(array2table([trace r L],'VariableNames',{'t','PID','uPID','aPID','PSO','uPSO','aPSO','MPC','uMPC','aMPC','ref','loadNm'}),sprintf('S%02d.csv',s))
end
T=array2table(data,'VariableNames',{'scenario','method','trial','R','Jfactor','IAE','ISE','ITAE','TV','Vrms','endMAE','rise','settle','peakAboveOnePct','batchSeconds'});
T.controller=names(T.method)'; writetable(T,'metrics.csv');
disp(reshape(data(data(:,3)==1,6),3,[])')
rng(440,'twister'); noise=.005*randn(600,100);
A=plant(ones(100,1),ones(100,1),h); Z=[];
for c=1:3
    g=base; m=[];
    if c==2,g=opt;elseif c==3,m=M;end
    [y,u]=runloop(A,4,t,h,repmat(g,100,1),F,m,noise);
    Z=[Z h*sum(abs(1-y))' sum(abs(diff([zeros(1,100);u])))']; %#ok<AGROW>
end
writetable(array2table(Z,'VariableNames',{'PID','tvPID','PSO','tvPSO','MPC','tvMPC'}),'noise.csv');
disp(median(Z));disp(sum(Z(:,3)<Z(:,1)))
disp(data(1:3,[9 12:14]))
disp(prctile(reshape(data(data(:,1)==9,6),100,3),[5 50 95]))
end

function P=plant(R,J,h)
P=zeros(numel(R),8);
for i=1:numel(R)
    j=.01*J(i);
    E=expm(h*[-.1/j .01/j 0 -1/j;-.02 -2*R(i) 2 0;zeros(2,4)]);
    P(i,:)=reshape(E(1:2,:),1,8);
end
end

function M=design(h)
% Augmented state: speed, current, constant opposing torque.
A=reshape(plant(1,1,h),2,4); M.A=[A(:,[1 2 4]);0 0 1];
M.B=[A(:,3);0]; C=[1 0 0];
M.K=place(M.A',C',[.84 .90 .94])';
H=zeros(50,3); D=zeros(50,1); x=zeros(3,1);
for k=1:50
    H(k,:)=C*M.A^k; x=M.A*x+M.B; D(k)=C*x;
end
% One free voltage held over horizon; exact scalar box minimizer.
M.w=[sum(D) -D'*H .0005]/(D'*D+.0005);
end

function [y,u,r,a,L]=runloop(P,s,t,h,g,F,M,noise)
N=size(P,1); r=ones(size(t)); L=0*t; limit=24;
if ismember(s,[2 10]), L(t>=2 & t<4)=.04; end
if s==3, r=.7+.3*sin(2*pi*.6*t);end
if s==7, limit=12;end
y=zeros(size(noise)); a=y; u=y;
old=zeros(N,1); I=old; d=old; last=old; x=zeros(3,N);
for k=1:numel(t)
    b=y(k,:)'; i=a(k,:)'; z=b+noise(k,:)'; e=r(k)-z;
    if isempty(M)
        d=(F*d+z-old)/(F+h); old=z;
        raw=g(:,1).*e+I-g(:,3).*d;
        cmd=max(-limit,min(limit,raw));
        I=I+h*g(:,2).*e.*((raw-cmd).*e<=0);
    else
        cmd=max(-limit,min(limit,M.w*[r(k)*ones(1,N);x;last']))';
    end
    applied=cmd;
    if ismember(s,[8 10]), applied=last;end
    if ~isempty(M)
        x=M.A*x+M.B*applied'+M.K*(z'-x(1,:));
    end
    last=cmd; u(k,:)=applied';
    if k<numel(t)
        y(k+1,:)=(P(:,1).*b+P(:,3).*i+P(:,5).*applied+P(:,7)*L(k))';
        a(k+1,:)=(P(:,2).*b+P(:,4).*i+P(:,6).*applied+P(:,8)*L(k))';
    end
end
end
