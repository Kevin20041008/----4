function plotLineResults(points, lines, titleText)
%PLOTLINERESULTS 绘制点云和提取出的线段

scatter(points(:,1), points(:,2), 12, 'filled'); hold on;
axis equal; grid on;
xlabel('x'); ylabel('y'); title(titleText);

for i = 1:numel(lines)
    ep = lines(i).endpoints;
    plot(ep(:,1), ep(:,2), 'LineWidth', 3);
    mid = mean(ep,1);
    text(mid(1), mid(2), sprintf('L%d', i), 'FontSize', 10, 'FontWeight', 'bold');
end
end
