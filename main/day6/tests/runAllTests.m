function [passed, total] = runAllTests()
% RUNALLTESTS  Runs every test_*.m script in this folder and prints a summary.
%   Each test runs in its own workspace, so the clear at the top of each
%   script cannot wipe this runner's variables.

    testFolder = fileparts(mfilename('fullpath'));
    files = dir(fullfile(testFolder, 'test_*.m'));
    results = cell(numel(files), 2);
    passed = 0;

    for i = 1:numel(files)
        name = erase(files(i).name, '.m');
        try
            evalc('runOne(fullfile(testFolder, files(i).name))');
            results(i,:) = {name, 'passed'};
            passed = passed + 1;
        catch err
            results(i,:) = {name, ['FAILED: ' err.message]};
        end
    end

    fprintf('\n%-24s %s\n', 'test', 'result');
    fprintf('%s\n', repmat('-', 1, 60));
    for i = 1:size(results, 1)
        fprintf('%-24s %s\n', results{i,1}, results{i,2});
    end
    total = numel(files);
    fprintf('\n%d of %d test files passed\n', passed, total);
end

function runOne(file)
    run(file);
end
