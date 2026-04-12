function GSD = getGSD(p1, p2, p1_w, p2_w)
    line_width_image = vecnorm(p2 - p1);
    line_width_world = vecnorm(p2_w - p1_w);
    GSD_lst = line_width_world ./ line_width_image;
    GSD = mean(GSD_lst, 'all');
end

