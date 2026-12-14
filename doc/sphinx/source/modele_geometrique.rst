Modèle géométrique
==================

Notations : :math:`A_1=(0,0)`, :math:`A_5=(l_0,0)`, angles mesurés depuis :math:`\vec{x}_0`.
Les articulations :math:`A_1` et :math:`A_5` sont actives (:math:`q_1`, :math:`q_4`),
les autres sont passives (:math:`q_2`, :math:`q_3`).

Fermeture de boucle
-------------------

.. math::

   \begin{cases}
   l_1\cos q_1 + l_2\cos q_2 + l_3\cos q_3 - l_4\cos q_4 - l_0 = 0\\
   l_1\sin q_1 + l_2\sin q_2 + l_3\sin q_3 - l_4\sin q_4 = 0
   \end{cases}

Modèle géométrique direct (MGD)
-------------------------------

Connaissant :math:`(q_1,q_4)` :

.. math::

   A_2 = l_1\cos q_1; \sin q_1,\qquad
   A_4 = \begin{pmatrix} l_0 + l_4\cos q_4\\ l_4\sin q_4\end{pmatrix}

:math:`A_3` est à l'intersection des cercles de centres :math:`A_2`, :math:`A_4`
et de rayons :math:`l_2`, :math:`l_3`. Avec :math:`d=\|A_4-A_2\|`,
:math:`\vec u=(A_4-A_2)/d` et :math:`\vec n` le vecteur :math:`\vec u` tourné de 90° :

.. math::

   a=\frac{l_2^2-l_3^2+d^2}{2d},\qquad h=\sqrt{l_2^2-a^2},\qquad
   A_3 = A_2 + a\,\vec u + h\,\vec n

La solution existe si :math:`|l_2-l_3|\le d\le l_2+l_3`.

Modèle géométrique inverse (MGI)
--------------------------------

Connaissant :math:`A_3=(x,y)`, avec :math:`r_1=\|A_3-A_1\|` et :math:`r_4=\|A_3-A_5\|` :

.. math::

   q_1 = \operatorname{atan2}(y,x) + \arccos\frac{l_1^2+r_1^2-l_2^2}{2\,l_1\,r_1}

.. math::

   q_4 = \operatorname{atan2}(y,x-l_0) - \arccos\frac{l_4^2+r_4^2-l_3^2}{2\,l_4\,r_4}

Les signes :math:`+` et :math:`-` correspondent à la configuration du schéma.

Implémentation
--------------

.. automodule:: pantograph.kinematics
   :members:
