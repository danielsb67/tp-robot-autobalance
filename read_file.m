%**************************************************************************
clear;
clc;
close all;
%**************************************************************************
% Parameters
filename = 'data.csv';
data = fopen(filename);
A = textscan(data,'%f','Delimiter',' ');
theta = A{1,1};
fclose(data);

for(i=1:length(theta)/2)
    theta_acc(i) = theta(2*i-1,1);
    theta_gyro(i) = theta(2*i,1);
end
    
%noise_model = 0.31659+0.17978*randn([length(theta_acc),1]);
subplot(211);
histfit(theta_acc);
title('\theta_{acc}');
%p = fitdist(theta_acc,'Normal'); 
%histfit(noise_model);
grid on;
subplot(212);
histfit(theta_gyro);
title('\theta_{gyro}');
%p = fitdist(theta_gyro,'Normal'); 
%histfit(noise_model);
grid on;

theta_acc_mean = mean(theta_acc);
theta_acc_var = var(theta_acc);
disp(['mean (acc) = ' , num2str(theta_acc_mean),' deg.      sigma = ' , num2str(sqrt(theta_acc_var)),' deg.     sigma² = ' , num2str(theta_acc_var)]);

theta_gyro_mean = mean(theta_gyro);
theta_gyro_var = var(theta_gyro);
disp(['mean (gyro) = ' , num2str(theta_gyro_mean),' deg.      sigma = ' , num2str(sqrt(theta_gyro_var)),' deg.     sigma² = ' , num2str(theta_gyro_var)]);