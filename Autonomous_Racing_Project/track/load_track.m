function raw_track = load_track(source, cfg)
%LOAD_TRACK Load a racetrack from built-in presets, CSV file, or drivingScenario.
%   raw_track = load_track(source, cfg)
%
%   Supported inputs for 'source':
%     'builtin_fsd'     - Formula Student Driverless technical circuit (~520 m)
%     'builtin_kidney'  - Kidney-bean chicane circuit (~320 m)
%     'builtin_gp'      - High-speed sweeping GP circuit (~1450 m)
%     '<path>.csv'      - CSV with [x, y, w_right, w_left] or [x, y]
%     drivingScenario   - Automated Driving Toolbox scenario object (or .m handle)

if nargin < 1 || isempty(source)
    source = 'builtin_fsd';
end
if nargin < 2 || isempty(cfg)
    cfg = default_config('FSD');
end

raw_track = struct();
raw_track.is_closed = true;

%% Case 1: Automated Driving Toolbox drivingScenario object
if ~ischar(source) && ~isstring(source)
    if isa(source, 'drivingScenario')
        raw_track = extract_from_driving_scenario(source, cfg);
        return;
    elseif isa(source, 'function_handle')
        sc = source();
        if isa(sc, 'drivingScenario')
            raw_track = extract_from_driving_scenario(sc, cfg);
            return;
        end
    end
    error('load_track:UnsupportedInput', 'Unsupported track input type: %s', class(source));
end

source = char(source);

%% Case 2: CSV File Import (TUMFTM 4-column or 2-column format)
if endsWith(lower(source), '.csv') || exist(source, 'file') == 2
    csv_path = source;
    if exist(csv_path, 'file') ~= 2
        candidate = fullfile(cfg.project.root, 'track', 'data', source);
        if exist(candidate, 'file') == 2
            csv_path = candidate;
        else
            error('load_track:FileNotFound', 'CSV track file not found: %s', source);
        end
    end

    data = readmatrix(csv_path, 'CommentStyle', '#');
    % Drop any NaN header rows parsed by readmatrix
    valid_rows = all(~isnan(data(:, 1:min(2, size(data, 2)))), 2);
    data = data(valid_rows, :);

    if size(data, 1) < 4 || size(data, 2) < 2
        error('load_track:InvalidCSV', 'CSV must have at least 4 rows and 2 columns [x, y].');
    end

    raw_track.name        = erase(get_filename_only(csv_path), '.csv');
    raw_track.source_type = 'csv';
    raw_track.x           = data(:, 1);
    raw_track.y           = data(:, 2);

    if size(data, 2) >= 4
        % TUMFTM convention: [x, y, w_tr_right, w_tr_left]
        raw_track.w_right = abs(data(:, 3));
        raw_track.w_left  = abs(data(:, 4));
    elseif size(data, 2) == 3
        raw_track.w_right = abs(data(:, 3));
        raw_track.w_left  = abs(data(:, 3));
    else
        half_w = 3.2;
        raw_track.w_right = half_w * ones(size(raw_track.x));
        raw_track.w_left  = half_w * ones(size(raw_track.x));
    end
    return;
end

%% Case 3: Built-in Parametric Benchmark Circuits
switch lower(source)
    case 'builtin_fsd'
        % Formula Student technical circuit (~520 m): fast main straight,
        % Turn 1 hairpin, Turn 2-3 sweeping arc, S-chicane, and final bend.
        pts = [ ...
             0.0,    0.0;
            45.0,    0.0;
            95.0,    0.0;
           122.0,    8.0;
           132.0,   28.0;
           120.0,   48.0;
            95.0,   54.0;
            68.0,   46.0;
            45.0,   42.0;
            28.0,   58.0;
            30.0,   84.0;
            52.0,  102.0;
            86.0,  108.0;
           118.0,  120.0;
           126.0,  144.0;
           105.0,  160.0;
            68.0,  156.0;
            30.0,  144.0;
           -10.0,  132.0;
           -36.0,  108.0;
           -44.0,   72.0;
           -38.0,   32.0;
           -24.0,    8.0 ...
        ];
        % Realistic mild width variation (half-widths 3.0 - 3.6 m -> total 6.0 - 7.2 m)
        n_wp = size(pts, 1);
        theta = linspace(0, 2*pi, n_wp + 1)';
        theta(end) = [];
        raw_track.name        = 'FSD Technical Circuit';
        raw_track.source_type = 'builtin_fsd';
        raw_track.x           = pts(:, 1);
        raw_track.y           = pts(:, 2);
        raw_track.w_left      = 3.3 + 0.3 * sin(2 * theta);
        raw_track.w_right     = 3.3 - 0.25 * cos(theta);

    case 'builtin_kidney'
        % Kidney-bean circuit with asymmetric fast right-hander and tight inner bend
        pts = [ ...
             0.0,   0.0;
            35.0,   0.0;
            68.0,   8.0;
            82.0,  34.0;
            72.0,  62.0;
            44.0,  72.0;
            18.0,  60.0;
             2.0,  46.0;
           -18.0,  58.0;
           -42.0,  56.0;
           -52.0,  32.0;
           -40.0,   8.0 ...
        ];
        raw_track.name        = 'Kidney-Bean Chicane';
        raw_track.source_type = 'builtin_kidney';
        raw_track.x           = pts(:, 1);
        raw_track.y           = pts(:, 2);
        raw_track.w_left      = 3.25 * ones(size(pts, 1), 1);
        raw_track.w_right     = 3.25 * ones(size(pts, 1), 1);

    case 'builtin_gp'
        % High-speed sweeping GP circuit (~1450 m)
        pts = [ ...
              0.0,    0.0;
            140.0,    0.0;
            290.0,    0.0;
            375.0,   24.0;
            395.0,   80.0;
            345.0,  125.0;
            265.0,  118.0;
            205.0,  145.0;
            180.0,  210.0;
            225.0,  275.0;
            200.0,  335.0;
            120.0,  345.0;
             40.0,  300.0;
            -35.0,  270.0;
           -115.0,  295.0;
           -170.0,  245.0;
           -155.0,  160.0;
           -105.0,   85.0;
            -75.0,   25.0 ...
        ];
        raw_track.name        = 'High-Speed Sweeping GP';
        raw_track.source_type = 'builtin_gp';
        raw_track.x           = pts(:, 1);
        raw_track.y           = pts(:, 2);
        raw_track.w_left      = 5.5 * ones(size(pts, 1), 1);
        raw_track.w_right     = 5.5 * ones(size(pts, 1), 1);

    case 'driving_scenario_demo'
        if cfg.toolboxes.has_driving
            sc = build_demo_driving_scenario();
            raw_track = extract_from_driving_scenario(sc, cfg);
        else
            warning('load_track:DrivingToolboxMissing', ...
                'Automated Driving Toolbox unavailable; falling back to ''builtin_fsd''.');
            raw_track = load_track('builtin_fsd', cfg);
        end

    otherwise
        error('load_track:UnknownSource', 'Unknown track source "%s".', source);
end
end

function raw_track = extract_from_driving_scenario(sc, cfg)
% Extract road centerline and boundaries from Automated Driving Toolbox drivingScenario.
if ~cfg.toolboxes.has_driving
    error('load_track:DrivingToolboxMissing', ...
        'Automated Driving Toolbox is required to parse drivingScenario objects.');
end

rb = roadBoundaries(sc);
if isempty(rb)
    error('load_track:EmptyScenario', 'drivingScenario contains no road boundaries.');
end

% Use outer/inner pair from first road with winding alignment & arc resampling
if numel(rb) >= 2
    b1 = strip_dup_close(rb{1}(:, 1:2));
    b2 = strip_dup_close(rb{2}(:, 1:2));
    n_res = max(250, cfg.track.n_points);
    b1_u = resample_closed_poly(b1, n_res);
    b2_u = resample_closed_poly(b2, n_res);

    % Circularly align b2_u start to b1_u(1,:) and enforce identical loop winding
    d2_start = sum((b2_u - b1_u(1, :)).^2, 2);
    [~, j0] = min(d2_start);
    b2_u = circshift(b2_u, -(j0 - 1), 1);
    b2_rev = [b2_u(1, :); flipud(b2_u(2:end, :))];
    if mean(sum((b1_u - b2_rev).^2, 2)) < mean(sum((b1_u - b2_u).^2, 2))
        b2_u = b2_rev;
    end

    center = 0.5 * (b1_u + b2_u);
    half_w = 0.5 * vecnorm(b1_u - b2_u, 2, 2);
else
    b1 = strip_dup_close(rb{1}(:, 1:2));
    center = b1;
    half_w = 3.5 * ones(size(b1, 1), 1);
end

raw_track = struct();
raw_track.name        = 'Driving Scenario Circuit';
raw_track.source_type = 'driving_scenario';
raw_track.is_closed   = true;
raw_track.x           = center(:, 1);
raw_track.y           = center(:, 2);
raw_track.w_left      = half_w;
raw_track.w_right     = half_w;
end

function pts = strip_dup_close(pts)
if size(pts, 1) > 3 && hypot(pts(end,1) - pts(1,1), pts(end,2) - pts(1,2)) < 1e-3
    pts(end, :) = [];
end
end

function pts_u = resample_closed_poly(pts, m)
seg = hypot(diff([pts(:,1); pts(1,1)]), diff([pts(:,2); pts(1,2)]));
keep = [true; seg(1:end-1) > 1e-5];
pts = pts(keep, :);
seg = hypot(diff([pts(:,1); pts(1,1)]), diff([pts(:,2); pts(1,2)]));
t_cum = [0; cumsum(seg)];
T = t_cum(end);
pts_ext = [pts; pts(1, :)];
t_q = linspace(0, T, m + 1)';
t_q(end) = [];
pts_u = interp1(t_cum, pts_ext, t_q, 'linear');
end

function sc = build_demo_driving_scenario()
sc = drivingScenario;
roadCenters = [ ...
     0,   0, 0;
    65,   0, 0;
   115,  35, 0;
    90,  95, 0;
    25,  88, 0;
   -35,  48, 0;
     0,   0, 0];
road(sc, roadCenters, 7.5, 'Name', 'DemoCircuit');
end

function fname = get_filename_only(fpath)
[~, name, ext] = fileparts(fpath);
fname = [name, ext];
end
