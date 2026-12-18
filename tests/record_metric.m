function m = record_metric(testName, reqs, key, value, op, limit, unit)
%RECORD_METRIC Store one measured value with its acceptance limit.
%   Appends to build/metrics/<testName>.json so the result writer can put
%   measured numbers (not just pass/fail) into results/mil_results.json.
%   op is one of '<=', '>=', '==', and the returned struct has a pass flag.
root = fileparts(fileparts(mfilename('fullpath')));
f = fullfile(root, 'build', 'metrics', [testName '.json']);
if isfile(f)
    s = jsondecode(fileread(f));
else
    s = struct('test', testName, 'requirements', {reqs}, 'metrics', struct([]));
end
switch op
    case '<=', ok = value <= limit;
    case '>=', ok = value >= limit;
    case '==', ok = isequal(value, limit);
    otherwise, error('record_metric:op', 'bad op %s', op);
end
m = struct('name', key, 'value', double(value), 'op', op, 'limit', double(limit), ...
           'unit', unit, 'pass', logical(ok));
if isempty(s.metrics)
    s.metrics = m;
else
    s.metrics(end+1) = m;
end
fid = fopen(f, 'w');
fwrite(fid, jsonencode(s, 'PrettyPrint', true));
fclose(fid);
end
