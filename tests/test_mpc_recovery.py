from types import SimpleNamespace
import unittest
import numpy as np
import visual_control as native
from visual_runtime.fast_policy import solve_centroidal_with_retry


class MpcRecoveryTests(unittest.TestCase):
    def test_injected_warm_failure_retries_the_same_problem_with_real_constraints(self):
        calls=[];actual=native.CentroidalMpc(12,.06)
        class Backend:
            def solve(self,*args):
                calls.append(args)
                if len(calls)==1:return SimpleNamespace(qp=SimpleNamespace(valid=False,status='Injected warm-start timeout',wall_ms=30.,violation=1.))
                return actual.solve(*args)
        state=np.array([0.,0.,.7]);z=np.zeros(3);feet=np.tile([0.,.1,0.,0.,-.1,0.],(12,1));contacts=np.ones((12,2),np.int32)
        result,attempts=solve_centroidal_with_retry(Backend(),state,z,z,33.341142,z,0.,feet,contacts)
        self.assertTrue(result.qp.valid,result.qp.status);self.assertEqual(len(calls),2)
        self.assertTrue(all(a is b for a,b in zip(calls[0],calls[1])))
        self.assertFalse(attempts[0]['valid']);self.assertTrue(attempts[1]['valid'])
        self.assertTrue(np.all(result.position[:,2]>=.48-1e-5));self.assertTrue(np.all(result.position[:,2]<=.82+1e-5))
        self.assertTrue(np.all(result.forces[:,[2,5]]>=-1e-5));self.assertTrue(np.all(result.forces[:,[2,5]]<=600.+1e-5))

    def test_repeated_failure_has_a_finite_retry_budget(self):
        calls=[]
        class Backend:
            def solve(self,*args):
                calls.append(args);return SimpleNamespace(qp=SimpleNamespace(valid=False,status='Injected infeasibility',wall_ms=1.,violation=1.))
        result,attempts=solve_centroidal_with_retry(Backend(),np.zeros(3))
        self.assertFalse(result.qp.valid);self.assertEqual(len(calls),2);self.assertEqual(len(attempts),2)


if __name__=='__main__':unittest.main()
