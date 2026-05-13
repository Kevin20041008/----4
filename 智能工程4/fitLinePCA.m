function line = fitLinePCA(pts)
%FITLINEPCA 用PCA/最小二乘正交距离拟合二维直线
%
% 直线形式：
%   point + t * direction
%   normal' * x + c = 0

centroid = mean(pts, 1);
X = pts - centroid;

if size(pts,1) < 2 || rank(X) == 0
    direction = [1, 0];
else
    [~,~,V] = svd(X, 'econ');
    direction = V(:,1)';       % 最大方差方向为直线方向
    direction = direction / norm(direction);
end

normal = [-direction(2), direction(1)];
c = -dot(normal, centroid);

% 将点投影到方向向量上，得到线段端点
proj = X * direction';
[tmin, iMin] = min(proj);
[tmax, iMax] = max(proj);
p1 = centroid + tmin * direction;
p2 = centroid + tmax * direction;

dist = abs(pointLineDistance(pts, normal, c));
rmse = sqrt(mean(dist.^2));

line.point = centroid;
line.direction = direction;
line.normal = normal;
line.c = c;
line.p1 = p1;
line.p2 = p2;
line.endpoints = [p1; p2];
line.numPoints = size(pts,1);
line.length = norm(p2 - p1);
line.rmse = rmse;
line.indices = [];
line.points = pts;
line.iMin = iMin;
line.iMax = iMax;
end
