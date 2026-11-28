function G = intersection_input_matrix(x,p)
%INTERSECTION_INPUT_MATRIX Exact input-affine full-model matrix, dx=f+G*[F;M2].
G=[mass_matrix(x,p)\[p.R 0;0 1;0 0;1 0;0 -1];zeros(7,2)];
end
