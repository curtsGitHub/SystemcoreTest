package first.robot.util.base;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Set;


//Based on 2910 StatusSignalRefresher
public class SignalRefresher {

    private static SignalRefresher instance;

    private final HashMap<Integer, List<StatusSignal<?>>> signalMap;
    private final HashMap<Integer, List<Integer>> toRefreshMap;
    private int maxMod = 0;

    private int refreshCount = 0;

    //singleton
    private SignalRefresher() {
        signalMap = new HashMap<>();
        toRefreshMap = new HashMap<>();
    }

    public void addSignal(StatusSignal<?>... signals) {
        addSignal(0, signals);
    }

    public void addSignal(int loopDelayCount, StatusSignal<?>... signals) {
        List<StatusSignal<?>> currentSignals = signalMap.get(loopDelayCount);
        if(currentSignals == null) {
            currentSignals = List.of(signals);
            signalMap.put(loopDelayCount, currentSignals);
        } else {
            currentSignals.addAll(List.of(signals));
        }
        updateRefreshMap();
    }

    //Yo don't use ts, just know the loop delay count
    public boolean removeSignal(StatusSignal<?>... signals) {
        boolean ret = true;
        for(StatusSignal<?> signal : signals) {
            for(int i = 0; i < signalMap.size(); i++) {
                if(signalMap.get(i).contains(signal)) {
                    if(!removeSignal(i, signal)) ret = false;
                }
            }
        }
        return ret;
    }

    public boolean removeSignal(int loopDelayCount, StatusSignal<?>... signals) {
        List<StatusSignal<?>> currentSignals = signalMap.get(loopDelayCount);
        if(currentSignals == null) {
            return false;
        } else {
            try {
                return currentSignals.removeAll(List.of(signals));
            } finally {
                updateRefreshMap();
            }
        }
    }

    //Check time and mem cost
    @SuppressWarnings("unchecked")
    private void updateRefreshMap() {
        toRefreshMap.clear();
        Set<Integer> keySet = signalMap.keySet();
        //Should only use primes, but this works for now
        for(int i : keySet) {
            maxMod *= i + 1;
        }
        ArrayList<Integer> toAdd = new ArrayList<>();
        for(int i = 0; i < maxMod; i++) {
            int finalI = i;
            toAdd.addAll(keySet.stream().filter(n -> finalI % n == 0).toList());
            toRefreshMap.put(i, (ArrayList<Integer>) toAdd.clone());
        }
    }

    public void refreshSignals() {
        List<Integer> toRefresh = toRefreshMap.get(refreshCount % maxMod);
        for(int i : toRefresh) {
            StatusSignal.refreshAll((BaseStatusSignal) signalMap.get(i));
        }
        refreshCount++;
    }

    public static SignalRefresher getInstance() {
        if(instance == null) {
            instance = new SignalRefresher();
        }
        return instance;
    }

}
