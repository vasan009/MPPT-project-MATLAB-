function build_standalone(outDir)
%BUILD_STANDALONE  Compile the MATLAB toolbox into a standalone application.
%
%   build_standalone()        builds into EVMotorDesign/standalone_matlab/
%   build_standalone(outDir)  builds into outDir
%
%   This is the MATLAB Compiler route to an executable. It needs MATLAB and
%   MATLAB Compiler on the build machine ONCE; the resulting application then
%   runs on any machine with the free MATLAB Runtime installed - no MATLAB
%   licence required on the target.
%
%   If you have no MATLAB at all, use the Python edition in
%   EVMotorDesign/standalone instead: it needs neither MATLAB nor the MATLAB
%   Runtime, and its executable is a single file of about 50 MB.
%
%   The Runtime version must match the MATLAB that built the application:
%   https://www.mathworks.com/products/compiler/matlab-runtime.html

arguments
    outDir (1,:) char = fullfile(evProjectRoot, 'standalone_matlab')
end

if isempty(ver('compiler'))
    error('build_standalone:noCompiler', ...
        ['MATLAB Compiler is not installed. Use the Python edition in ' ...
         'EVMotorDesign/standalone for a build that needs no MathWorks ' ...
         'software at all.']);
end

root = evProjectRoot;
if ~exist(outDir, 'dir'), mkdir(outDir); end

srcFiles = dir(fullfile(root, 'src', '*.m'));
srcPaths = fullfile({srcFiles.folder}, {srcFiles.name});

fprintf('Building standalone application into %s\n', outDir);
fprintf('  entry point : EVMotorDesignApp.m\n');
fprintf('  attaching   : %d functions from src/\n', numel(srcPaths));

args = { ...
    '-m', ...                                   % standalone application
    '-o', 'EVMotorDesign', ...                  % output name
    '-d', outDir, ...                           % output directory
    '-v', ...                                   % verbose
    fullfile(root, 'app', 'EVMotorDesignApp.m')};
for k = 1:numel(srcPaths)
    args{end+1} = '-a';          %#ok<AGROW>
    args{end+1} = srcPaths{k};   %#ok<AGROW>
end

mcc(args{:});

fprintf('\nDone. The application is in %s\n', outDir);
fprintf(['Install the matching MATLAB Runtime on any machine that should ' ...
         'run it:\n  https://www.mathworks.com/products/compiler/matlab-runtime.html\n']);
end
