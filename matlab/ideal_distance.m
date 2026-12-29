function d=ideal_distance(X,shape,L)
% Axle centre in pre-established experiment coordinates, no alignment.
switch char(shape)
    case 'straight'
        d=path_distance(X,[0 0;L 0]);
    case 'square'
        d=path_distance(X,[0 0;L 0;L L;0 L;0 0]);
    case 'circle'
        d=abs(hypot(X(:,1),X(:,2)-5)-5);
    otherwise
        error('Unknown shape');
end
end
