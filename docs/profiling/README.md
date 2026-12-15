# Profilage des calculateurs (DO-1)

Pour chaque machine candidate (et le Mac M4 de développement) :

```sh
./build/dev/acai_bench --dir <dossier sur le disque à mesurer>
```

Coller le tableau obtenu dans `docs/profiling/<machine>.md` avec : modèle exact, OS et version, alimentation (batterie ou secteur), température ambiante si pertinente.
Ces mesures calibrent les cibles initiales de PRF-01 et PRF-02 ; elles ne remplacent pas les mesures temps réel sous PREEMPT_RT (ROB-04), à faire sur le calculateur cible.
