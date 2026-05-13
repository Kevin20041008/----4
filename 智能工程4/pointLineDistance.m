function d = pointLineDistance(pts, normal, c)
%POINTLINEDISTANCE 计算点到直线的有符号距离
%
% 直线：normal(1)*x + normal(2)*y + c = 0
% normal 应为单位法向量

d = pts * normal(:) + c;
end
