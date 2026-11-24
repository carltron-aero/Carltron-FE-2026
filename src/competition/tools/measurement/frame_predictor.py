"""Reversible uint8 row prediction of native bytes. Never crops or quantizes."""
import numpy as np


def checked_lag(length,lag):
    if type(lag) is not int or not 1<=lag<=min(length,1024**2):
        raise ValueError('Invalid bounded native predictor lag')
    return lag


def predict(payload,lag):
    data=np.frombuffer(payload,dtype=np.uint8);checked_lag(len(data),lag)
    result=data.copy()
    np.subtract(data[lag:],data[:-lag],out=result[lag:])
    return result.tobytes()


def restore(payload,lag):
    data=np.frombuffer(payload,dtype=np.uint8);checked_lag(len(data),lag)
    padded=np.zeros(((len(data)+lag-1)//lag)*lag,dtype=np.uint8)
    padded[:len(data)]=data
    result=np.cumsum(padded.reshape(-1,lag),axis=0,dtype=np.uint8)
    return result.ravel()[:len(data)].tobytes()
