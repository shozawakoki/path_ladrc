function key=path_key(c,source)
key={c.site,c.shape,c.side,c.frame,c.origin,char(source),c.(char(source)),...
    c.([char(source) '_offset']),c.tf_child,strcmp(c.condition,'grass')};
end
