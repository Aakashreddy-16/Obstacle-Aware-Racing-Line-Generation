function tb = check_toolboxes(verbose)
%CHECK_TOOLBOXES Detect installed/licensed MATLAB toolboxes and log fallbacks.
%   tb = check_toolboxes(verbose) inspects Optimization Toolbox, Automated
%   Driving Toolbox, Curve Fitting Toolbox, Robotics System Toolbox,
%   Simulink, and Vehicle Dynamics Blockset without throwing errors if any
%   product is absent.

if nargin < 1
    verbose = true;
end

tb = struct();
tb.matlab_version = version;

tb.has_optim    = safe_check('Optimization_Toolbox', 'optim', 'quadprog') && (exist('fmincon', 'file') > 0);
tb.has_driving  = safe_check('Automated_Driving_Toolbox', 'driving', 'drivingScenario');
tb.has_curvefit = safe_check('Curve_Fitting_Toolbox', 'curvefit', 'csape');
tb.has_robotics = safe_check('Robotics_System_Toolbox', 'robotics', 'bicycleKinematics');
tb.has_simulink = safe_check('Simulink', 'simulink', 'sim');
tb.has_vdb      = safe_check('Vehicle_Dynamics_Blockset', 'vdynblks', '');

if verbose
    fprintf('=== MATLAB Environment & Toolbox Check ===\n');
    fprintf('MATLAB Version            : %s\n', tb.matlab_version);
    print_status('Optimization Toolbox',       tb.has_optim,    'Base MATLAB projected QP & pattern/trust-region NLP');
    print_status('Automated Driving Toolbox',  tb.has_driving,  'Built-in circuits & CSV track import');
    print_status('Curve Fitting Toolbox',      tb.has_curvefit, 'Base MATLAB periodic cubic spline solver');
    print_status('Robotics System Toolbox',    tb.has_robotics, 'Base MATLAB kinematic/dynamic bicycle ODEs');
    print_status('Simulink (Eval 2)',          tb.has_simulink, 'MATLAB closed-loop simulation (Eval 1 unaffected)');
    print_status('Vehicle Dynamics Blockset',  tb.has_vdb,      'Dynamic Bicycle Simulink fallback (Eval 2)');
    fprintf('==========================================\n');
end
end

function ok = safe_check(license_name, ver_short, sym_name)
ok_lic = false;
ok_ver = false;
ok_sym = true;

try
    ok_lic = logical(license('test', license_name));
catch
    ok_lic = false;
end

try
    v = ver(ver_short);
    ok_ver = ~isempty(v);
catch
    ok_ver = false;
end

if ~isempty(sym_name)
    ok_sym = (exist(sym_name, 'file') > 0) || (exist(sym_name, 'class') > 0);
end

ok = (ok_lic || ok_ver) && ok_sym;
end

function print_status(label, available, fallback_desc)
if available
    fprintf('  [OK]       %-28s -> Primary solver/blockset enabled\n', label);
else
    fprintf('  [FALLBACK] %-28s -> Using: %s\n', label, fallback_desc);
end
end
