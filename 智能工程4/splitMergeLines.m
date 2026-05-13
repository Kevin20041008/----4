function lines = splitMergeLines(points, params)
%SPLITMERGELINES Split-and-Merge分裂合并法提取二维点云直线
%
% 输入：
%   points : N×2，有序二维点云
%   params.distThreshold         分裂距离阈值
%   params.minPoints             最小点数
%   params.mergeAngleThreshold   合并角度阈值，单位：度
%   params.mergeDistThreshold    合并距离阈值
%
% 输出：
%   lines : 直线段结构体数组

N = size(points,1);
segments = splitRecursive(points, 1, N, params);

% 初步拟合每个线段
lines = repmat(emptyLine(), 0, 1);
for i = 1:size(segments,1)
    idx = segments(i,1):segments(i,2);
    if numel(idx) >= params.minPoints
        line = fitLinePCA(points(idx,:));
        line.indices = idx(:);
        lines(end+1) = line; %#ok<AGROW>
    end
end

% 合并相邻且共线的线段
lines = mergeSegments(points, lines, params);
end

function segments = splitRecursive(points, left, right, params)
% 递归分裂
idx = left:right;
pts = points(idx,:);

if numel(idx) < 2 * params.minPoints
    segments = [left, right];
    return;
end

line = fitLinePCA(pts);
dist = abs(pointLineDistance(pts, line.normal, line.c));
[maxDist, localMaxIdx] = max(dist);
globalMaxIdx = left + localMaxIdx - 1;

if maxDist > params.distThreshold && ...
        (globalMaxIdx - left + 1) >= params.minPoints && ...
        (right - globalMaxIdx + 1) >= params.minPoints
    seg1 = splitRecursive(points, left, globalMaxIdx, params);
    seg2 = splitRecursive(points, globalMaxIdx, right, params);
    segments = [seg1; seg2];
else
    segments = [left, right];
end
end

function lines = mergeSegments(points, lines, params)
if isempty(lines)
    return;
end

changed = true;
while changed
    changed = false;
    newLines = repmat(emptyLine(), 0, 1);
    i = 1;
    while i <= numel(lines)
        if i < numel(lines) && canMerge(lines(i), lines(i+1), params)
            mergedIdx = [lines(i).indices(:); lines(i+1).indices(:)];
            mergedLine = fitLinePCA(points(mergedIdx,:));
            mergedLine.indices = mergedIdx;
            newLines(end+1) = mergedLine; %#ok<AGROW>
            i = i + 2;
            changed = true;
        else
            newLines(end+1) = lines(i); %#ok<AGROW>
            i = i + 1;
        end
    end
    lines = newLines;
end
end

function flag = canMerge(lineA, lineB, params)
% 方向夹角
cosang = abs(dot(lineA.direction, lineB.direction));
cosang = min(max(cosang, -1), 1);
angle = acosd(cosang);

% 互相验证端点到对方直线距离
pts = [lineA.endpoints; lineB.endpoints];
distA = abs(pointLineDistance(pts, lineA.normal, lineA.c));
distB = abs(pointLineDistance(pts, lineB.normal, lineB.c));

flag = angle < params.mergeAngleThreshold && ...
       mean(distA) < params.mergeDistThreshold && ...
       mean(distB) < params.mergeDistThreshold;
end

function line = emptyLine()
line = struct('point',[],'direction',[],'normal',[],'c',[], ...
    'p1',[],'p2',[],'endpoints',[],'numPoints',0,'length',0, ...
    'rmse',0,'indices',[],'points',[],'iMin',[],'iMax',[]);
end
