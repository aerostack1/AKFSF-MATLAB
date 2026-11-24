function f = create(name)
% CREATE  Make a car filter by name (replaces copying a file over kalmanfilter.cpp).
%
%   f = filters.create('ekf_answer');
%
% Names: 'kalmanfilter' (the working file, filters.KalmanFilter),
%        'lkf_student', 'lkf_answer', 'ekf_student', 'ekf_answer', 'ukf_student', 'ukf_answer'.
% You can also pass a filter object (returned as is), a class name such as 'filters.MyFilter',
% or a function handle that returns a filter object.
if nargin < 1 || isempty(name)
    name = 'kalmanfilter';
end
if isa(name, 'function_handle')
    f = name();
    return;
end
if isobject(name)
    f = name;
    return;
end
switch lower(strrep(name, '-', '_'))
    case {'kalmanfilter', 'kf', 'default'}
        f = filters.KalmanFilter();
    case 'lkf_student'
        f = filters.LKFStudent();
    case {'lkf_answer', 'lkf'}
        f = filters.LKFAnswer();
    case 'ekf_student'
        f = filters.EKFStudent();
    case {'ekf_answer', 'ekf'}
        f = filters.EKFAnswer();
    case 'ukf_student'
        f = filters.UKFStudent();
    case {'ukf_answer', 'ukf'}
        f = filters.UKFAnswer();
    otherwise
        f = feval(name);
end
if ~isa(f, 'filters.KalmanFilterBase')
    error('filters:create', 'Filter must derive from filters.KalmanFilterBase');
end
end
