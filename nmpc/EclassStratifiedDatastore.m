classdef EclassStratifiedDatastore < matlab.io.Datastore & matlab.io.datastore.Shuffleable
    % Supply fixed stratum counts per epoch and allocate them across batches.
    properties (Access=private)
        Inputs
        Targets
        Groups
        EpochCounts
        BatchSize
        Stream
        Order
        Position = 1
    end

    methods
        function obj = EclassStratifiedDatastore(inputs,targets,groups,epochCounts,batchSize,stream)
            obj.Inputs = inputs;
            obj.Targets = targets;
            obj.Groups = groups;
            obj.EpochCounts = epochCounts;
            obj.BatchSize = batchSize;
            obj.Stream = stream;
            rows = cell(size(epochCounts));
            for g = 1:numel(rows)
                pool = find(groups==g);
                assert(~isempty(pool) || epochCounts(g)==0,'Missing samples for a requested stratum.');
                draw = zeros(epochCounts(g),1);
                filled = 0;
                while filled < numel(draw)
                    count = min(numel(pool),numel(draw)-filled);
                    draw(filled+(1:count)) = pool(randperm(stream,numel(pool),count));
                    filled = filled+count;
                end
                rows{g} = draw;
            end
            remaining = epochCounts;
            obj.Order = zeros(sum(remaining),1);
            for first = 1:batchSize:numel(obj.Order)
                count = min(batchSize,sum(remaining));
                ideal = count*remaining/sum(remaining);
                quota = floor(ideal);
                [~,rank] = sort(ideal-quota,'descend');
                add = rank(1:count-sum(quota));
                quota(add) = quota(add)+1;
                index = cell(size(rows));
                for g = 1:numel(rows)
                    consumed = epochCounts(g)-remaining(g);
                    index{g} = rows{g}(consumed+(1:quota(g)));
                end
                batch = vertcat(index{:});
                obj.Order(first+(0:count-1)) = batch(randperm(stream,count));
                remaining = remaining-quota;
            end
        end

        function tf = hasdata(obj)
            tf = obj.Position<=numel(obj.Order);
        end

        function [data,info] = read(obj)
            index = obj.Order(obj.Position);
            data = {obj.Inputs(index,:),obj.Targets(index,:)};
            info = struct();
            obj.Position = obj.Position+1;
        end

        function reset(obj)
            obj.Position = 1;
        end

        function output = shuffle(obj)
            output = EclassStratifiedDatastore(obj.Inputs,obj.Targets,obj.Groups,obj.EpochCounts,obj.BatchSize,obj.Stream);
        end

        function fraction = progress(obj)
            fraction = (obj.Position-1)/numel(obj.Order);
        end
    end
end
