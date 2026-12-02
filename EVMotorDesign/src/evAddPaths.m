function evAddPaths()
%EVADDPATHS  Put the EV motor design toolbox on the MATLAB path.
r = fileparts(mfilename('fullpath'));
root = fileparts(r);
addpath(fullfile(root,'src'), fullfile(root,'app'), ...
        fullfile(root,'examples'), fullfile(root,'models'));
fprintf('EVMotorDesign on path (%s).\n', root);
end
