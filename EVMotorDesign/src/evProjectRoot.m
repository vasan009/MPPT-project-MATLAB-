function root = evProjectRoot()
%EVPROJECTROOT  Absolute path of the EVMotorDesign project folder.
root = fileparts(fileparts(mfilename('fullpath')));
end
