function [plan, space] = run_pair()
% Reproduce the order in the MATLAB R2022b archive.
% Reset only once. The spatial scene inherits the stream after the planar run.
prior = rng;
restore = onCleanup(@() rng(prior)); %#ok<NASGU>
rng('default');
plan = scene2d();
space = scene3d();
end