function build_model
% Standalone sampled closed loop. Default gains reproduce S02.
mdl='MotorLoop';
if bdIsLoaded(mdl), error('Close MotorLoop before rebuilding.');end
new_system(mdl);
set_param(mdl,'Solver','FixedStepDiscrete','FixedStep','0.01','StopTime','5.99','ReturnWorkspaceOutputs','on');
add_block('simulink/Sources/Constant',[mdl '/Target'],'Value','1','SampleTime','.01','Position',[35 65 75 95]);
add_block('simulink/Sources/Step',[mdl '/Apply'],'Time','2','After','.04','SampleTime','.01','Position',[190 255 225 285]);
add_block('simulink/Sources/Step',[mdl '/Release'],'Time','4','After','-.04','SampleTime','.01','Position',[190 335 225 365]);
add_block('simulink/Math Operations/Add',[mdl '/Torque'],'Position',[280 270 310 350]);
add_block('simulink/User-Defined Functions/MATLAB Function',[mdl '/PIDF'],'Position',[150 60 260 140]);
chart=find(sfroot,'-isa','Stateflow.EMChart','Path',[mdl '/PIDF']);
G=readmatrix('gains.csv'); g=G(2,:);
chart.Script=strjoin(["function u=control(r,y)";"persistent I d last";...
    "if isempty(I), I=0;d=0;last=0;end";string(sprintf('Kp=%.16g;Ki=%.16g;Kd=%.16g;F=%.16g;',g));...
    "e=r-y; d=(F*d+y-last)/(F+.01);last=y;";"v=Kp*e+I-Kd*d;";...
    "u=min(24,max(-24,v));";"if (v-u)*e<=0, I=I+.01*Ki*e; end";"end"],newline);
add_block('simulink/Signal Routing/Mux',[mdl '/Inputs'],'Inputs','2','Position',[365 85 370 175]);
sys=c2d(ss([-10 1;-.02 -2],[0 -100;2 0],[1 0],[0 0]),.01);
add_block('simulink/Discrete/Discrete State-Space',[mdl '/DC motor'],'A',mat2str(sys.A,17),'B',mat2str(sys.B,17),'C','[1 0]','D','[0 0]','SampleTime','.01','Position',[440 95 590 165]);
add_block('simulink/Sinks/To Workspace',[mdl '/Speed'],'VariableName','omega','SaveFormat','Array','Position',[720 110 830 150]);
add_block('simulink/Sinks/Scope',[mdl '/Scope'],'Position',[755 25 795 65]);
% Keep the speed feedback above the load branch.
blocks=find_system(mdl,'SearchDepth',1,'Type','Block');
for j=1:numel(blocks)
    set_param(blocks{j},'FontName','Times New Roman','FontSize','12');
end
set_param([mdl '/Inputs'],'ShowName','off');
links={'Target/1','PIDF/1';'Apply/1','Torque/1';'Release/1','Torque/2';'Torque/1','Inputs/2';'PIDF/1','Inputs/1';'Inputs/1','DC motor/1';'DC motor/1','Speed/1';'DC motor/1','Scope/1';'DC motor/1','PIDF/2'};
for k=1:size(links,1), add_line(mdl,links{k,1},links{k,2},'autorouting','on');end
save_system(mdl,[mdl '.slx']); out=sim(mdl);
T=readtable('S02.csv'); err=max(abs(T.PSO-out.omega));disp(err);assert(err<1e-8)
close_system(mdl,0);
end
