package top.kzre.curve.catmullrom2d;

import top.kzre.curve.bezier2d.*;

public final class CatmullRom2D {
    private static final Spec impl = new CatmullRomImpl2DImpl();

    private CatmullRom2D() {}

    public static Pair eval(CRCurve curve, double t) {
        return impl.eval(curve, t);
    }

    public static Pair deriv(CRCurve curve, double t) {
        return impl.deriv(curve, t);
    }

    public static Pair deriv2(CRCurve curve, double t) {
        return impl.deriv2(curve, t);
    }

    public static AABB aabb(CRCurve curve) {
        return impl.aabb(curve);
    }

    public static void split(CRCurve curve, double t, CRCurve out1, CRCurve out2) {
        impl.split(curve, t, out1, out2);
    }

    public static Curve toBezierCurve(CRCurve curve) {
        return impl.toBezierCurve(curve);
    }

    public static CRCurve insertPoint(CRCurve curve, int index, Pair point) {
        return impl.insertPoint(curve, index, point);
    }

    public static CRCurve deletePoint(CRCurve curve, int index) {
        return impl.deletePoint(curve, index);
    }

    public static CRCurve reverse(CRCurve curve) {
        return impl.reverse(curve);
    }

    public static Pair[] sample(CRCurve curve, int count) {
        return impl.sample(curve, count);
    }

    public static ClosestPointResult closestPoint(CRCurve curve, Pair point) {
        return impl.closestPoint(curve, point);
    }

    public static CRCurve translate(CRCurve curve, double dx, double dy) {
        return impl.translate(curve, dx, dy);
    }

    public static CRCurve scale(CRCurve curve, double sx, double sy, double cx, double cy) {
        return impl.scale(curve, sx, sy, cx, cy);
    }

    public static void divide(CRCurve curve, int idx, CRCurve out1, CRCurve out2) {
        impl.divide(curve, idx, out1, out2);
    }

    public interface Spec {
        Pair eval(CRCurve curve, double t);
        Pair deriv(CRCurve curve, double t);
        Pair deriv2(CRCurve curve, double t);
        AABB aabb(CRCurve curve);
        void split(CRCurve curve, double t, CRCurve out1, CRCurve out2);
        Curve toBezierCurve(CRCurve curve);
        CRCurve insertPoint(CRCurve curve, int index, Pair point);
        CRCurve deletePoint(CRCurve curve, int index);
        CRCurve reverse(CRCurve curve);
        Pair[] sample(CRCurve curve, int count);
        ClosestPointResult closestPoint(CRCurve curve, Pair point);
        CRCurve translate(CRCurve curve, double dx, double dy);
        CRCurve scale(CRCurve curve, double sx, double sy, double cx, double cy);
        void divide(CRCurve curve, int idx, CRCurve out1, CRCurve out2);
    }
}