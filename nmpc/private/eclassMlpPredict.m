function command = eclassMlpPredict(model,features)
%ECLASSMLPPREDICT Evaluate the trained policy without the training toolbox.
z = (double(features)-model.inputMean)./model.inputScale;
for layer = 1:numel(model.weights)
    z = model.weights{layer}*z+model.biases{layer};
    if layer < numel(model.weights)
        z = z./(1+exp(-z));
    end
end
command = min(max(z,[-1;zeros(4,1)]),1).*model.actionScale;
end
