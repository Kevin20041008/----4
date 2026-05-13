%% 2D点云直线提取算法对比
% 作业4：实现2D点云直线提取算法
% 方法1：Split-and-Merge 分裂合并法
% 方法2：RANSAC 随机采样一致性法


clear; clc; close all;
rng(7);  % 固定随机种子，方便复现实验结果

%% 1. 生成模拟二维点云
% 可以把 points 替换为自己的 N×2 点云数据
params.noiseSigma = 0.035;     % 高斯噪声标准差
params.outlierRatio = 0.10;    % 离群点比例
params.pointsPerLine = 80;     % 每条真实直线上的点数

[points, gtLines] = generatePointCloud(params);

fprintf('点云总数：%d\n', size(points,1));
fprintf('真实直线条数：%d\n\n', numel(gtLines));

%% 2. Split-and-Merge 直线提取
smParams.distThreshold = 0.08;     % 点到拟合直线最大允许距离
smParams.minPoints = 12;           % 一个线段至少包含的点数
smParams.mergeAngleThreshold = 8;  % 合并时方向夹角阈值，单位：度
smParams.mergeDistThreshold = 0.10;% 合并时点到线距离阈值

tic;
smLines = splitMergeLines(points, smParams);
timeSM = toc;

%% 3. RANSAC 多直线提取
ransacParams.distThreshold = 0.07; % 内点距离阈值
ransacParams.minInliers = 35;      % 一条直线最少内点数
ransacParams.maxIter = 800;        % 每条线最大随机采样次数
ransacParams.maxLines = 10;        % 最多提取直线数

tic;
ransacLines = ransacLinesExtract(points, ransacParams);
timeRANSAC = toc;

%% 4. 可视化结果
figure('Name','2D点云直线提取算法对比','Color','w','Position',[100 100 1300 420]);

subplot(1,3,1);
scatter(points(:,1), points(:,2), 12, 'filled'); hold on; axis equal; grid on;
title('原始2D点云');
xlabel('x'); ylabel('y');
for k = 1:numel(gtLines)
    plot(gtLines{k}.p(:,1), gtLines{k}.p(:,2), 'LineWidth', 2);
end
legend('点云','真实直线','Location','best');

subplot(1,3,2);
plotLineResults(points, smLines, sprintf('Split-and-Merge：%d条，%.4fs', numel(smLines), timeSM));

subplot(1,3,3);
plotLineResults(points, ransacLines, sprintf('RANSAC：%d条，%.4fs', numel(ransacLines), timeRANSAC));

%% 5. 输出定量指标
fprintf('================ 实验结果 ================\n');
fprintf('Split-and-Merge 提取直线数：%d，运行时间：%.6f s\n', numel(smLines), timeSM);
for i = 1:numel(smLines)
    fprintf('  SM Line %d: 点数=%d, 长度=%.3f, RMSE=%.4f\n', ...
        i, smLines(i).numPoints, smLines(i).length, smLines(i).rmse);
end

fprintf('\nRANSAC 提取直线数：%d，运行时间：%.6f s\n', numel(ransacLines), timeRANSAC);
for i = 1:numel(ransacLines)
    fprintf('  RANSAC Line %d: 点数=%d, 长度=%.3f, RMSE=%.4f\n', ...
        i, ransacLines(i).numPoints, ransacLines(i).length, ransacLines(i).rmse);
end

%% 6. 简要结论
fprintf('\n================ 分析结论 ================\n');
fprintf(['1. Split-and-Merge 利用点云序列的空间连续性，适合激光雷达按扫描顺序得到的点云；' ...
         '速度较快，但对离群点和点序较敏感。\n']);
fprintf(['2. RANSAC 对离群点鲁棒性更强，能从无序点云中提取多条直线；' ...
         '但随机迭代带来一定计算开销，参数选择会影响结果。\n']);
fprintf(['3. 距离阈值过小会导致漏检或线段被分裂，过大会导致不同直线被合并；' ...
         '实际使用时应结合传感器噪声和点云尺度调节。\n']);
