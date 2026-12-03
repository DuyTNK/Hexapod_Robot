
clc;

% Kiem tra du lieu trong Workspace
if ~exist("timeData", "var") || ~exist("distanceData", "var")
    error("Khong tim thay timeData hoac distanceData trong Workspace.");
end

t = timeData(:);
d = distanceData(:);

if isempty(t) || isempty(d) || numel(t) ~= numel(d)
    error("Du lieu rong hoac hai mang khong cung kich thuoc.");
end

% Loai bo mau khong hop le
valid = isfinite(t) & isfinite(d);
t = t(valid);
d = d(valid);

if numel(t) < 2
    error("Can it nhat 2 mau du lieu de tao video.");
end

% Sap xep du lieu theo thoi gian
[t, idx] = sort(t);
d = d(idx);

% Thong so video
videoFile = "HC_SR04_distance_video.mp4";
fps = 20;
duration = 5;
totalFrames = fps * duration;

% Noi suy du lieu de duong bieu dien chuyen dong muot
tSmooth = linspace(t(1), t(end), totalFrames);
dSmooth = interp1(t, d, tSmooth, "linear");

% Tao cua so do thi
fig = figure( ...
    "Name", "HC-SR04 Measurement Video", ...
    "NumberTitle", "off", ...
    "Color", "w", ...
    "Position", [100 100 1000 600]);

ax = axes(fig);
hold(ax, "on");
grid(ax, "on");
grid(ax, "minor");
box(ax, "on");

xlabel(ax, "Time (s)");
ylabel(ax, "Distance (cm)");
title(ax, "HC-SR04 Distance Measurement");

set(ax, ...
    "FontName", "Times New Roman", ...
    "FontSize", 13, ...
    "LineWidth", 1);

xlim(ax, [t(1), t(end)]);

dMin = min(d);
dMax = max(d);
margin = max(1, 0.1 * (dMax - dMin));
ylim(ax, [dMin - margin, dMax + margin]);

% Tao duong do thi va diem danh dau
p = plot(ax, NaN, NaN, ...
    "b-", "LineWidth", 2);

marker = plot(ax, NaN, NaN, ...
    "ro", ...
    "MarkerFaceColor", "r", ...
    "MarkerSize", 6);

% Khoi tao file video MP4
v = VideoWriter(videoFile, "MPEG-4");
v.FrameRate = fps;
v.Quality = 95;

open(v);

try
    for k = 1:totalFrames

        % Cap nhat duong do thi
        set(p, ...
            "XData", tSmooth(1:k), ...
            "YData", dSmooth(1:k));

        % Cap nhat vi tri diem do hien tai
        set(marker, ...
            "XData", tSmooth(k), ...
            "YData", dSmooth(k));

        drawnow;

        % Ghi khung hinh vao video
        frame = getframe(fig);
        writeVideo(v, frame);
    end

    close(v);

    fprintf("\nDa xuat video thanh cong!\n");
    fprintf("Ten file: %s\n", videoFile);
    fprintf("Thoi luong: %.1f giay\n", totalFrames/fps);
    fprintf("Frame rate: %d FPS\n", fps);
    fprintf("Tong so khung hinh: %d\n", totalFrames);

catch ME
    close(v);
    rethrow(ME);
end
