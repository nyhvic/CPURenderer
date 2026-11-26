#include"render/integrator.h"
#include"render/bsdf.h"
#include<limits>
#include<algorithm>

constexpr double kTMax = std::numeric_limits<double>::infinity();

static Color radianceNormal(const Scene& scene, const Ray& ray);
static Color radianceMaterialID(const Scene& scene, const Ray& ray);
static Color radianceVisibility(const Scene& scene, const Ray& ray, PCG32& rng);
static Color radianceDirect(const Scene& scene, const Ray& ray, PCG32& rng);
static Color radiancePathBSDF(const Scene& scene, const Ray& ray, PCG32& rng, const IntegratorSettings& integrator);
static Color radiancePath(const Scene& scene, const Ray& ray, PCG32& rng, const IntegratorSettings& integrator);

static Color skyColor(const Ray& ray);
static Color normalToColor(const Vec3& normal);
static Color materialColor(int id);
static bool validDirection(const Material& m, const Vec3& wi, const Vec3& ng, const Vec3& ns);

Color radiance(const Scene& scene, const Ray& ray, PCG32& rng, const IntegratorSettings& integrator) {
	// in CPU renderer, render mode's switch case overhead is fewer
	// TODO : after direct, indirect, and so on..., make it Integrator class
	switch (integrator.mode) {
	case RenderMode::Normal:
		return radianceNormal(scene, ray);
	case RenderMode::MaterialID:
		return radianceMaterialID(scene, ray);
	case RenderMode::Visibility:
		return radianceVisibility(scene, ray, rng);
	case RenderMode::Direct:
		return radianceDirect(scene, ray, rng);
	case RenderMode::PathBSDF:
		return radiancePathBSDF(scene, ray, rng, integrator);
	case RenderMode::Path:
		return radiancePath(scene, ray, rng, integrator);
	}
	return Color(0, 0, 0);
}

static Color radianceNormal(const Scene& scene, const Ray& ray) {
	HitRecord rec;
	if (scene.intersect(ray, 0.0, kTMax, rec)) return normalToColor(rec.shadingNormal);
	return skyColor(ray);
}

static Color radianceMaterialID(const Scene& scene, const Ray& ray) {
	HitRecord rec;
	if (scene.intersect(ray, 0.0, kTMax, rec)) return materialColor(scene.materialID(rec));
	return skyColor(ray);
}

static Color radianceVisibility(const Scene& scene, const Ray& ray, PCG32& rng) {
	HitRecord rec;
	if (!scene.intersect(ray, 0.0, kTMax, rec)) return Color(0,0,0);

	const Point3 x = rec.hitPoint;
	const Color& em = scene.material(scene.materialID(rec)).emission;
	if (em.x > 0 || em.y > 0 || em.z > 0) return Color(1, 1, 1);
	Vec3 n = faceForward(rec.normal, ray.direction);
	LightSample s = scene.sampleLight(x, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());

	if (s.pdfSolidAngle <= 0 || dot(n, s.wi) <= 0 || !scene.visible(x,n,s.point,s.normal)) return Color(0, 0, 0);
	return Color(1, 1, 1);
}

static Color skyColor(const Ray& ray) {
	double s = 0.5 * (ray.direction.y + 1.0);
	return (1.0 - s) * Color(1.0, 1.0, 1.0) + s * Color(0.5, 0.7, 1.0);
}

static Color normalToColor(const Vec3& normal) {
	// just to see sphere's normal, and map to RGB color
	return 0.5 * (normal + Color(1, 1, 1));
}

static Color materialColor(int id) {
	static const Color kPalette[] = {
		Color(0.90, 0.10, 0.10),   // red
		Color(0.10, 0.80, 0.10),   // green
		Color(0.15, 0.30, 0.95),   // blue
		Color(0.95, 0.85, 0.10),   // yellow
		Color(0.10, 0.85, 0.85),   // cyan
		Color(0.90, 0.15, 0.85),   // magenta
		Color(1.00, 0.50, 0.05),   // orange
		Color(0.55, 0.25, 0.85),   // purple
		Color(0.95, 0.95, 0.95),   // white
		Color(0.50, 0.50, 0.50),   // gray
	};
	constexpr int kPaletteSize = static_cast<int>(sizeof(kPalette) / sizeof(kPalette[0]));

	if (id < 0) return Color(0, 0, 0);        // invalid id → black
	return kPalette[id % kPaletteSize];
}

Color estimateDirectLight(const Scene& scene, const Point3& x, const Vec3& ng,const Vec3& ns, const Vec3& wo, const Material& material, PCG32& rng, bool useMIS) {
	// at x, f(wo,wi) * L_e * V * \cos\theta_x / pdf_w = \frac{ f_{s,210}^{\bot} L_{e,21} }{ p_lifgt{w_{1}} } * w_light
	// TODO : unify notation
	LightSample s = scene.sampleLight(x, rng.nextDouble(), rng.nextDouble(), rng.nextDouble());
	if (s.pdfSolidAngle <= 0) return Color(0.0);

	double cosX = dot(ns, s.wi); //cos\theta_x
	if (cosX <= 0)return Color(0.0);
	if (dot(ng, s.wi) <= 0) return Color(0.0);

	Color f = evalBSDF(material, ns, wo, s.wi); // f(wo,wi)
	if (isBlack(f)) return Color(0.0);

	double weight = useMIS ? powerHeuristic(s.pdfSolidAngle, pdfBSDF(material, ns, wo, s.wi)) : 1.0; // w_light, MIS weight or 1.0(noMIS)

	if (!scene.visible(x, ng, s.point, s.normal)) return Color(0.0); // visibility V

	// s.radiance = L_e
	return f * s.radiance * (cosX * weight / s.pdfSolidAngle); // element-wise
}

static Color radianceDirect(const Scene& scene, const Ray& ray, PCG32& rng) {
	// L_{e,1,0} + \frac{ f_{s,210}^{\bot} L_{e,21} }{ p_{w_{1}} }
	HitRecord rec;
	if (!scene.intersect(ray, 0.0, kTMax, rec)) return Color(0.0);

	const Material& m = scene.material(scene.materialID(rec));
	Vec3 wo = -ray.direction;

	Color L(0.0);
	if (maxComponent(m.emission) > 0 && dot(rec.normal, wo) > 0) L += m.emission; // m is light source, L_{e,1,0}
	
	const Vec3 ng = faceForward(rec.normal, ray.direction);   // p_{i+1}'s geometric normal, wo side
	const Vec3 ns = faceForward(rec.shadingNormal, -ng);   // // p_{i+1}'s shading normal, same side as ng
	L += estimateDirectLight(scene, rec.hitPoint, ng, ns, wo, m, rng, false); // \frac{ f_{s,210}^{\bot} L_{e,21} }{ p_{w_{1}} }
	return L;
}

static Color radiancePathBSDF(const Scene& scene, const Ray& ray, PCG32& rng, const IntegratorSettings& integrator) {
	/*
		L(p_1, w_0) \approx \sum_{i=0}^{D} \beta_i L_{e,i+1,i}
		  &= L_{e,10} \\
		  &+ \frac{ f_{s,210}^{\bot} L_{e,21} }{ p_{w_{1}} } \\
		  &+ \frac{ f_{s,210}^{\bot} f_{s,321}^{\bot} L_{e,32} }{ p_{w_{1}} \, p_{w_{2}} } \\
		  &+ \frac{ f_{s,210}^{\bot} f_{s,321}^{\bot} f_{s,432}^{\bot} L_{e,43} }{ p_{w,_{1}} \, p_{w_{2}} \, p_{w_{3}} } \\
		  &+ \cdots

		\beta_0 = 1, \beta_{i+1} = \beta_i \, f_{s,i+2,i+1,i}^{\bot} / p_{w_{i+1}}

		p_0 = camera, p_{i+1} = first hit from p_i, D = maxDepth
		w_i                  : p_i <- p_{i+1}   (= wo at p_{i+1})
		L_{e,i+1,i}          : L_e(p_i <- p_{i+1}), front face of an emitter only
		f_{s,i+2,i+1,i}^{\bot} : f_s(p_i <- p_{i+1} <- p_{i+2}) \cos\theta_{i+1}   (face-forwarded normal)
		p_{w_{i+1}}            : solid angle pdf of sampling w_{i+1} (p_{i+1} -> p_{i+2}) at p_{i+1}
		*/
	Color L(0.0);
	Color beta(1.0);
	HitRecord rec;
	Ray r = ray;

	for (int i = 0; ; ++i) {
		// direct emission
		if (!scene.intersect(r, 0.0, kTMax, rec))break;
		const Material& m = scene.material(scene.materialID(rec)); // p_{i+1} 's material
		Vec3 wo = -r.direction; // w_i : p_{i} <- p_{i+1}

		if (maxComponent(m.emission) > 0 && dot(rec.normal, wo) > 0) L += beta * m.emission; // m is light source, beta_{i}* L_{e,i+1,i}

		if (i == integrator.maxDepth)break;

		// BSDF sampling
		const Vec3 ng = faceForward(rec.normal, r.direction);   // p_{i+1}'s geometric normal, wo side
		const Vec3 ns = faceForward(rec.shadingNormal, -ng);   //  p_{i+1}'s shading normal, same side as ng

		BSDFSample s = sampleBSDF(m, ns, wo, dot(rec.normal, wo) > 0, rng.nextDouble(), rng.nextDouble());
		if (!validDirection(m, s.wi, ng, ns)) break;
		if (s.pdfSolidAngle <= 0)break;
		beta = beta * s.f * (std::abs(dot(ns, s.wi)) / s.pdfSolidAngle); // beta_{i+1} = beta_i * f_{s,i+2,i+1,i}^\bot / p_{w_{i+1}}
		if (isBlack(beta))break;
		r = spawnRay(rec.hitPoint, rec.normal, s.wi);
	}
	return L;
}

static Color radiancePath(const Scene& scene, const Ray& ray, PCG32& rng, const IntegratorSettings& integrator) {
	/*
	L(p_1, w_0) \approx \sum_{i=0}^{D} \beta_i \left[ W_B(w_i) L_{e,i+1,i}
						+ W_E(w_{i+1}) \frac{ f_{s,i+2,i+1,i}^{\bot} L_{e,i+2,i+1} }{ p_E(w_{i+1}) } \right]
	  &= L_{e,10} \\
	  &+ W_B(w_1) \frac{ f_{s,210}^{\bot} L_{e,21} }{ p_B(w_1) } + W_E(w_1) \frac{ f_{s,210}^{\bot} L_{e,21} }{ p_E(w_1) } \\
	  &+ W_B(w_2) \frac{ f_{s,210}^{\bot} f_{s,321}^{\bot} L_{e,32} }{ p_B(w_1) \, p_B(w_2) }
	   + W_E(w_2) \frac{ f_{s,210}^{\bot} f_{s,321}^{\bot} L_{e,32} }{ p_B(w_1) \, p_E(w_2) } \\
	  &+ \cdots

	\beta_0 = 1, \beta_{i+1} = \beta_i \, f_{s,i+2,i+1,i}^{\bot} / p_B(w_{i+1})
	W_B(w_i) = \frac{ p_B(w_i)^2 }{ p_B(w_i)^2 + p_E(w_i)^2 }, W_E(w_i) = \frac{ p_E(w_i)^2 }{ p_B(w_i)^2 + p_E(w_i)^2 }   (power heuristic)
	W_B(w_0) = 1 (camera ray, p_E = 0), E term only for i < D

	p_0 = camera, p_{i+1} = first hit from p_i, D = maxDepth
	w_i                    : p_i <- p_{i+1}   (= wo at p_{i+1})
	L_{e,i+1,i}            : L_e(p_i <- p_{i+1}), front face of an emitter only
	f_{s,i+2,i+1,i}^{\bot} : f_s(p_i <- p_{i+1} <- p_{i+2}) \cos\theta_{i+1}   (face-forwarded normal)
	p_B(w_{i+1})           : solid angle pdf of sampling w_{i+1} at p_{i+1} by BSDF sampling
	p_E(w_{i+1})           : solid angle pdf of sampling w_{i+1} at p_{i+1} by emitter sampling (pdfLight)
	W_B, W_E               : MIS weight of BSDF / emitter sampling
	B and E terms use different p_{i+2} (each technique samples its own direction)
*/
	Color L(0.0);
	Color beta(1.0);
	HitRecord rec;
	Ray r = ray;
	Point3 prevPoint(0.0);
	double prevPDFBSDF = 1.0;
	bool prevSpecular = true; // prev has delta distribution, conductor or dielectric, for MIS weight of direct emission

	for (int i = 0; ; ++i) {
		// direct emission
		if (!scene.intersect(r, 0.0, kTMax, rec))break;
		const Material& m = scene.material(scene.materialID(rec)); // p_{i+1} 's material
		Vec3 wo = -r.direction; // w_i : p_{i} <- p_{i+1}

		if (maxComponent(m.emission) > 0 && dot(rec.normal, wo) > 0) {
			double pLight = prevSpecular ? 0.0 : scene.pdfLight(prevPoint, rec.hitPoint, rec.normal);
			double wB = powerHeuristic(prevPDFBSDF, pLight); // W_B(w_i), p_B(w_i) = prevPDFBSDF, p_E(w_i) = pLight
			L += beta * m.emission * wB; // \beta_i W_B(w_i) L_{e,i+1,i}
		}

		if (i == integrator.maxDepth)break;
		const Vec3 ng = faceForward(rec.normal, r.direction);   // p_{i+1}'s geometric normal, wo side
		const Vec3 ns = faceForward(rec.shadingNormal, -ng);   // p_{i+1}'s shading normal, same side as ng

		// emitter sampling
		if (!isDelta(m)) L += beta * estimateDirectLight(scene, rec.hitPoint, ng, ns, wo, m, rng, true); // \beta_i W_E(w_{i+1}) f_{s,i+2,i+1,i}^{\bot} L_{e,i+2,i+1} / p_E(w_{i+1})

		// BSDF sampling
		BSDFSample s = sampleBSDF(m, ns, wo, dot(rec.normal, wo) > 0, rng.nextDouble(), rng.nextDouble());
		if (!validDirection(m, s.wi, ng, ns)) break;
		if (s.pdfSolidAngle <= 0)break;
		beta = beta * s.f * (std::abs(dot(ns, s.wi)) / s.pdfSolidAngle); // \beta_{i+1} = \beta_i f_{s,i+2,i+1,i}^{\bot} / p_B(w_{i+1})
		if (isBlack(beta))break;

		// Russian roulette: continue to p_{i+2} with probability q, E[beta / q · 1{u < q}] = beta
		// q = min(max(beta), 0.95), starts at vertex rrDepth + 1; rrDepth > maxDepth disables RR
		if (i + 1 >= integrator.rrDepth) {
			double q = std::min(maxComponent(beta), 0.95);
			double u = rng.nextDouble();
			if (u >= q)break;
			beta /= q;
		}

		prevPoint = rec.hitPoint;
		prevPDFBSDF = s.pdfSolidAngle;
		prevSpecular = s.isDelta;
		r = spawnRay(rec.hitPoint, rec.normal, s.wi);
	}
	return L;
}

// sampled direction must leave on the side its lobe allows, judged by the geometric normal too (no light leaks)
// ng, ns: same side as wo. reflection: above both normals, transmission (glass only): below both
static bool validDirection(const Material& m, const Vec3& wi, const Vec3& ng, const Vec3& ns) {
	if (dot(wi, ng) > 0) return dot(wi, ns) > 0;
	return m.type == MaterialType::Dielectric && dot(wi, ns) < 0;
}