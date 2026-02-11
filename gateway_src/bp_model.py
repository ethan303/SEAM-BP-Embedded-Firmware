import joblib
import numpy as np
import os

class BPEstimator:
    def __init__(self, model_path, scaler_path=None):
        """
        Loads the regression model from a .joblib file.
        Optional: Loads a scaler if your model requires normalized inputs.
        """
        if not os.path.exists(model_path):
            raise FileNotFoundError(f"Model file not found: {model_path}")
            
        print(f"Loading model from {model_path}...")
        self.model = joblib.load(model_path)
        
        # If you used StandardScaler or MinMax during training, load it here
        self.scaler = None
        if scaler_path and os.path.exists(scaler_path):
            print(f"Loading scaler from {scaler_path}...")
            self.scaler = joblib.load(scaler_path)
            
        print("SEAM-BP Regression Model Ready")

    def predict(self, input_features):
        """
        Runs inference on a list or array of features.
        Expected features: [Heart Rate, PTT, PIR, Rise Time, etc.]
        """
        # 1. Convert to 2D numpy array [1, n_features] for scikit-learn
        features_array = np.array(input_features).reshape(1, -1)
        
        # 2. Scale features if a scaler was provided
        if self.scaler:
            features_array = self.scaler.transform(features_array)
            
        # 3. Run Inference
        # Returns an array like [[120.5, 80.2]] (Systolic, Diastolic)
        prediction = self.model.predict(features_array)
        
        # 4. Return as a simple dictionary
        # Assuming model outputs [Systolic, Diastolic]
        return {
            "systolic": float(prediction[0][0]),
            "diastolic": float(prediction[0][1])
        }