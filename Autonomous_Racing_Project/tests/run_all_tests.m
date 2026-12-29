function summary = run_all_tests()
%RUN_ALL_TESTS Execute complete automated test suite for Evaluation 1.
%   summary = run_all_tests() runs all unit and integration tests in /tests.

tests_dir = fileparts(mfilename('fullpath'));
project_root = fileparts(tests_dir);
addpath(fullfile(project_root, 'config'));
setup_project_paths();

test_funcs = { ...
    @test_vehicle_models, ...
    @test_track_pipeline, ...
    @test_velocity_profile, ...
    @test_min_curvature_qp, ...
    @test_min_time_opt, ...
    @test_eval1_pipeline ...
};

test_names = { ...
    'test_vehicle_models', ...
    'test_track_pipeline', ...
    'test_velocity_profile', ...
    'test_min_curvature_qp', ...
    'test_min_time_opt', ...
    'test_eval1_pipeline' ...
};

fprintf('=====================================================\n');
fprintf('  Running Autonomous_Racing_Project Eval 1 Test Suite\n');
fprintf('=====================================================\n');

passed = false(numel(test_funcs), 1);
elapsed = zeros(numel(test_funcs), 1);
errors = cell(numel(test_funcs), 1);

for i = 1:numel(test_funcs)
    t0 = tic;
    try
        test_funcs{i}();
        passed(i) = true;
    catch ME
        passed(i) = false;
        errors{i} = ME.message;
        fprintf('[FAIL] %s -> %s\n', test_names{i}, ME.message);
    end
    elapsed(i) = toc(t0);
end

fprintf('-----------------------------------------------------\n');
fprintf('  Summary: %d / %d test suites passed (Total: %.2f s)\n', ...
    sum(passed), numel(test_funcs), sum(elapsed));
fprintf('=====================================================\n');

summary = struct('names', {test_names}, 'passed', passed, 'elapsed_s', elapsed, 'errors', {errors});
end
