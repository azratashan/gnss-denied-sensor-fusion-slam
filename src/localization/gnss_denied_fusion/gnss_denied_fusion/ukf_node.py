"""Kendi UKF'imizin ROS 2 düğümü.

Topic'ler, zaman damgası mantığı, R seçimi, kovaryans ve TF yayını ekf_node.py'den
olduğu gibi devralınır; yalnızca filtre çekirdeği değişir. Böylece karşılaştırmada
görülen fark düğümden değil filtreden gelir.
"""

from gnss_denied_fusion.ekf_node import EkfNode, run
from gnss_denied_fusion.ukf import ALPHA, BETA, KAPPA, Ukf


class UkfNode(EkfNode):
    NAME = 'ukf_node'

    def make_filter(self, q, distance_noise):
        # Parametrelerin anlamı ve seçim gerekçesi ukf.py başındadır.
        return Ukf(q, *(self.declare_parameter(name, default).value for name, default in
                        [('alpha', ALPHA), ('beta', BETA), ('kappa', KAPPA)]),
                   distance_noise=distance_noise)


def main(args=None):
    run(UkfNode, args)
