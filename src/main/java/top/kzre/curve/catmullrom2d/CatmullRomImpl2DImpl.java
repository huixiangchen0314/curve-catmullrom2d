package top.kzre.curve.catmullrom2d;

import top.kzre.curve.bezier2d.*;

import java.util.ArrayList;
import java.util.List;

public class CatmullRomImpl2DImpl implements CatmullRom2D.Spec {

    @Override
    public Pair eval(CRCurve curve, double t) {
        return Bezier2D.eval(curve.getBezierCurve(), t);
    }

    @Override
    public Pair deriv(CRCurve curve, double t) {
        return Bezier2D.deriv(curve.getBezierCurve(), t);
    }

    @Override
    public Pair deriv2(CRCurve curve, double t) {
        return Bezier2D.deriv2(curve.getBezierCurve(), t);
    }

    @Override
    public AABB aabb(CRCurve curve) {
        return Bezier2D.aabb(curve.getBezierCurve());
    }

    @Override
    public void split(CRCurve curve, double t, CRCurve out1, CRCurve out2) {
        // 在参数 t 处获取点，将其插入控制点序列，然后构建左右两条新曲线
        Pair newPoint = eval(curve, t);
        List<Pair> pts = curve.getPoints();
        int segCount = curve.getBezierCurve().getSegmentCount();
        double scaled = t * segCount;
        int idx = (int) Math.floor(scaled);
        if (idx >= segCount) idx = segCount - 1;

        List<Pair> leftPoints = new ArrayList<>(pts.subList(0, idx + 1));
        leftPoints.add(newPoint);
        List<Pair> rightPoints = new ArrayList<>();
        rightPoints.add(newPoint);
        rightPoints.addAll(pts.subList(idx + 1, pts.size()));

        // 创建新的 CRCurve，保持原曲线的张力、参数类型和闭合（左右都不闭合）
        CRCurve left = new CRCurve(leftPoints, false, curve.getTension(), curve.getParamType());
        CRCurve right = new CRCurve(rightPoints, false, curve.getTension(), curve.getParamType());

        out1.copyFrom(left);
        out2.copyFrom(right);
    }

    @Override
    public Curve toBezierCurve(CRCurve curve) {
        return curve.getBezierCurve();
    }

    @Override
    public CRCurve insertPoint(CRCurve curve, int index, Pair point) {
        List<Pair> pts = new ArrayList<>(curve.getPoints());
        pts.add(index, point);
        return new CRCurve(pts, curve.isClosed(), curve.getTension(), curve.getParamType());
    }

    @Override
    public CRCurve deletePoint(CRCurve curve, int index) {
        List<Pair> pts = new ArrayList<>(curve.getPoints());
        if (pts.size() <= 2) return curve; // 至少保留两点
        pts.remove(index);
        return new CRCurve(pts, curve.isClosed(), curve.getTension(), curve.getParamType());
    }

    @Override
    public CRCurve reverse(CRCurve curve) {
        List<Pair> pts = new ArrayList<>(curve.getPoints());
        java.util.Collections.reverse(pts);
        return new CRCurve(pts, curve.isClosed(), curve.getTension(), curve.getParamType());
    }

    @Override
    public Pair[] sample(CRCurve curve, int count) {
        return Bezier2D.sample(curve.getBezierCurve(), count);
    }

    @Override
    public ClosestPointResult closestPoint(CRCurve curve, Pair point) {
        return Bezier2D.closestPoint(curve.getBezierCurve(), point);
    }

    @Override
    public CRCurve translate(CRCurve curve, double dx, double dy) {
        List<Pair> pts = new ArrayList<>();
        for (Pair p : curve.getPoints()) {
            pts.add(new Pair(p.getX() + dx, p.getY() + dy));
        }
        return new CRCurve(pts, curve.isClosed(), curve.getTension(), curve.getParamType());
    }

    @Override
    public CRCurve scale(CRCurve curve, double sx, double sy, double cx, double cy) {
        List<Pair> pts = new ArrayList<>();
        for (Pair p : curve.getPoints()) {
            double nx = cx + (p.getX() - cx) * sx;
            double ny = cy + (p.getY() - cy) * sy;
            pts.add(new Pair(nx, ny));
        }
        return new CRCurve(pts, curve.isClosed(), curve.getTension(), curve.getParamType());
    }

    @Override
    public void divide(CRCurve curve, int idx, CRCurve out1, CRCurve out2) {
        List<Pair> points = curve.getPoints();
        int n = points.size();
        if (idx < 0 || idx >= n) {
            throw new IndexOutOfBoundsException("Index " + idx + " out of bounds [0, " + (n - 1) + "]");
        }
        if (n < 2) {
            throw new IllegalStateException("CRCurve must have at least 2 control points");
        }

        double tension = curve.getTension();
        ParamType paramType = curve.getParamType();

        if (idx == 0) {
            // 左空，右为完整曲线
            out1.copyFrom(new CRCurve(new ArrayList<Pair>(), false, tension, paramType));
            out2.copyFrom(curve.copy());
        } else if (idx == n - 1) {
            out1.copyFrom(curve.copy());
            out2.copyFrom(new CRCurve(new ArrayList<Pair>(), false, tension, paramType));
        } else {
            List<Pair> leftPoints = new ArrayList<>(points.subList(0, idx + 1));
            List<Pair> rightPoints = new ArrayList<>(points.subList(idx, n));
            out1.copyFrom(new CRCurve(leftPoints, false, tension, paramType));
            out2.copyFrom(new CRCurve(rightPoints, false, tension, paramType));
        }
    }
}