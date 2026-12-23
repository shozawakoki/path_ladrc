function d=path_distance(X,P)
d=inf(size(X,1),1);
for i=1:size(P,1)-1
    b=P(i+1,:)-P(i,:);
    h=sum(b.^2);
    % Bounding box lower bound prunes segments without changing projection.
    lo=min(P(i,:),P(i+1,:)); hi=max(P(i,:),P(i+1,:));
    if i==1
        take=true(size(d));
    else
        take=(max(0,max(lo(1)-X(:,1),X(:,1)-hi(1))).^2+...
            max(0,max(lo(2)-X(:,2),X(:,2)-hi(2))).^2)<d;
    end
    if ~any(take), continue; end
    r=X(take,:)-P(i,:);
    if h>0
        u=max(0,min(1,(r*b')/h));
        r=r-u.*b;
    end
    d(take)=min(d(take),sum(r.^2,2));
end
d=sqrt(d);
d(any(~isfinite(X),2))=NaN;
end
