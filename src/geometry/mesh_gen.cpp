#include"geometry/mesh_gen.h"

std::vector<Triangle> makeGridMesh(int nx, int ny, double width, double height, double z) {
	std::vector<Triangle> triangles;
	double dx = width / nx;
	double dy = height / ny;
	for (int i = 0; i < nx; ++i) {
		for (int j = 0; j < ny; ++j) {
			Point3 v0(i * dx - width / 2, j * dy - height / 2, z);
			Point3 v1((i + 1) * dx - width / 2, j * dy - height / 2, z);
			Point3 v2((i + 1) * dx - width / 2, (j + 1) * dy - height / 2, z);
			Point3 v3(i * dx - width / 2, (j + 1) * dy - height / 2, z);
			// Two triangles per grid cell
			triangles.emplace_back(v0, v1, v2);
			triangles.emplace_back(v0, v2, v3);
		}
	}
	return triangles;
}

std::vector<Triangle> makeUvSphereMesh(int uSegments, int vSegments, double radius, const Point3& center) {
    assert(uSegments >= 3 && vSegments >= 2 && radius > 0);

    std::vector<Point3> vertices;
    vertices.reserve(static_cast<size_t>(vSegments + 1) * uSegments);

    for (int j = 0; j <= vSegments; ++j) {
        double phi = kPi * j / vSegments;
        double sinPhi = std::sin(phi);
        double cosPhi = std::cos(phi);
        if (j == vSegments) {       
            sinPhi = 0.0;
            cosPhi = -1.0;
        }
        for (int i = 0; i < uSegments; ++i) {
            double theta = 2.0 * kPi * i / uSegments;
            Vec3 dir(sinPhi * std::cos(theta), cosPhi, sinPhi * std::sin(theta));
            vertices.push_back(center + radius * dir);
        }
    }

    auto index = [uSegments](int i, int j) {
        return j * uSegments + (i % uSegments);
        };

    std::vector<Triangle> triangles;
    triangles.reserve(static_cast<size_t>(2) * uSegments * (vSegments - 1));

    for (int j = 0; j < vSegments; ++j) {
        for (int i = 0; i < uSegments; ++i) {
            Point3 const& p00 = vertices[index(i, j)];
            Point3 const& p10 = vertices[index(i + 1, j)];
            Point3 const& p11 = vertices[index(i + 1, j + 1)];
            Point3 const& p01 = vertices[index(i, j + 1)];

            if (j != 0)             triangles.emplace_back(p00, p10, p11);
            if (j != vSegments - 1) triangles.emplace_back(p00, p11, p01); 
        }
    }
    return triangles;
}