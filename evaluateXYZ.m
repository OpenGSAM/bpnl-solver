function [x_off, y_off, z_off] = evaluateXYZ(GSD, H, off)
    x_off = off(1) / GSD;
    y_off = off(2) / GSD;
    z_off = off(3) / H;
end

