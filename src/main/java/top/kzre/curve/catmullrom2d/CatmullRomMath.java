package top.kzre.curve.catmullrom2d;

import top.kzre.curve.bezier2d.Pair;
import top.kzre.curve.bezier2d.Segment;

import java.util.List;

/**
 * Catmull‑Rom 样条的数学工具类，提供参数计算与贝塞尔段转换。
 * 所有方法均为纯函数，不依赖外部状态。
 */
public final class CatmullRomMath {

    private CatmullRomMath() {}

    /**
     * 根据参数化类型计算控制点序列对应的参数 t 数组。
     * t[0] = 0，后续值按所选方式累加。
     *
     * @param points 控制点列表
     * @param type   参数化类型
     * @return 与 points 等长的参数数组
     */
    public static double[] computeParams(List<Pair> points, ParamType type) {
        int n = points.size();
        double[] t = new double[n];
        t[0] = 0.0;
        for (int i = 1; i < n; i++) {
            double dx = points.get(i).getX() - points.get(i - 1).getX();
            double dy = points.get(i).getY() - points.get(i - 1).getY();
            double dist = Math.hypot(dx, dy);
            switch (type) {
                case UNIFORM:
                    t[i] = t[i - 1] + 1.0;
                    break;
                case CHORDAL:
                    t[i] = t[i - 1] + dist;
                    break;
                case CENTRIPETAL:
                    t[i] = t[i - 1] + Math.sqrt(dist);
                    break;
                default:
                    throw new IllegalArgumentException("Unknown ParamType");
            }
        }
        return t;
    }

    /**
     * 将 Catmull‑Rom 的一段 (P1→P2) 转换为三次贝塞尔 Segment。
     * 使用前后两点 P0, P3 以及参数 t0..t3 计算切线。
     *
     * @param p0      前一个控制点
     * @param p1      段起点
     * @param p2      段终点
     * @param p3      后一个控制点
     * @param t0      p0 的参数
     * @param t1      p1 的参数
     * @param t2      p2 的参数
     * @param t3      p3 的参数
     * @param tension 张力系数 (0, 1]
     * @return 对应的贝塞尔 Segment (a = P1, d = P2, b = P1 + m1/3, c = P2 - m2/3)
     */
    public static Segment toBezierSegment(Pair p0, Pair p1, Pair p2, Pair p3,
                                          double t0, double t1, double t2, double t3,
                                          double tension) {
        // 避免除零
        double denom1 = t2 - t0;
        double denom2 = t3 - t1;
        if (denom1 < 1e-12) denom1 = 1e-12;
        if (denom2 < 1e-12) denom2 = 1e-12;

        double factor1 = (t2 - t1) / denom1;
        double factor2 = (t2 - t1) / denom2;

        // 切线向量 (未缩放)
        double m1x = (p2.getX() - p0.getX()) * factor1;
        double m1y = (p2.getY() - p0.getY()) * factor1;
        double m2x = (p3.getX() - p1.getX()) * factor2;
        double m2y = (p3.getY() - p1.getY()) * factor2;

        // 应用张力（通常为0.5，1.0为原始Catmull‑Rom切线）
        double scale = tension; // 直接作为缩放因子，也可以按需调整
        m1x *= scale;
        m1y *= scale;
        m2x *= scale;
        m2y *= scale;

        // 贝塞尔控制点
        double b1x = p1.getX() + m1x / 3.0;
        double b1y = p1.getY() + m1y / 3.0;
        double b2x = p2.getX() - m2x / 3.0;
        double b2y = p2.getY() - m2y / 3.0;

        return new Segment(
                new Pair(p1.getX(), p1.getY()),   // a
                new Pair(b1x, b1y),               // b
                new Pair(b2x, b2y),               // c
                new Pair(p2.getX(), p2.getY())    // d
        );
    }
}