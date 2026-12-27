clear; clc; close all;

path = "D:\Steam\steamapps\common\Kerbal Space Program\Screenshots\KerbalStarTracker\";

fn = "prograde2.png";

I = imread(path + fn);
I = im2gray(I);
I = im2double(I);

figure;
imshow(I, []);
title('Kerbal Star Tracker Image');

figure;
surf(I, 'EdgeColor', 'none');
view(3);
colormap turbo;
colorbar;
xlabel('Pixel X');
ylabel('Pixel Y');
zlabel('Intensity');
title('Star Field Intensity Distribution');


fn = "retrograde2.png";

I = imread(path + fn);
I = im2gray(I);
I = im2double(I);

figure;
imshow(I, []);
title('Kerbal Star Tracker Image');

figure;
surf(I, 'EdgeColor', 'none');
view(3);
colormap turbo;
colorbar;
xlabel('Pixel X');
ylabel('Pixel Y');
zlabel('Intensity');
title('Star Field Intensity Distribution');
